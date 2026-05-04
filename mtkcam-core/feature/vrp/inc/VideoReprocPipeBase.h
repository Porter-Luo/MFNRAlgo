/* Copyright Statement:
 *
 * This software/firmware and related documentation ("MediaTek Software") are
 * protected under relevant copyright laws. The information contained herein
 * is confidential and proprietary to MediaTek Inc. and/or its licensors.
 * Without the prior written permission of MediaTek inc. and/or its licensors,
 * any reproduction, modification, use or disclosure of MediaTek Software,
 * and information contained herein, in whole or in part, shall be strictly
 * prohibited.
 *
 * MediaTek Inc. (C) 2020. All rights reserved.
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
 * ACKNOWLEDGES THAT IT IS RECEIVER'S SOLE RESPONSIBILITY TO OBTAIN FROM ANY
 * THIRD PARTY ALL PROPER LICENSES CONTAINED IN MEDIATEK SOFTWARE. MEDIATEK
 * SHALL ALSO NOT BE RESPONSIBLE FOR ANY MEDIATEK SOFTWARE RELEASES MADE TO
 * RECEIVER'S SPECIFICATION OR TO CONFORM TO A PARTICULAR STANDARD OR OPEN
 * FORUM. RECEIVER'S SOLE AND EXCLUSIVE REMEDY AND MEDIATEK'S ENTIRE AND
 * CUMULATIVE LIABILITY WITH RESPECT TO THE MEDIATEK SOFTWARE RELEASED HEREUNDER
 * WILL BE, AT MEDIATEK'S OPTION, TO REVISE OR REPLACE THE MEDIATEK SOFTWARE AT
 * ISSUE, OR REFUND ANY SOFTWARE LICENSE FEES OR SERVICE CHARGE PAID BY RECEIVER
 * TO MEDIATEK FOR SUCH MEDIATEK SOFTWARE AT ISSUE.
 *
 * The following software/firmware and/or related documentation ("MediaTek
 * Software") have been modified by MediaTek Inc. All revisions are subject to
 * any receiver's applicable license agreements with MediaTek Inc.
 */

#ifndef FEATURE_VRP_INC_VIDEOREPROCPIPEBASE_H_
#define FEATURE_VRP_INC_VIDEOREPROCPIPEBASE_H_

#include <condition_variable>
#include <deque>
#include <memory>
#include <mutex>
#include <string>
#include <utility>
#include <unordered_map>

#include "mtkcam-core/feature/vrp/VideoReprocPipe.h"
#include "mtkcam-core/feature/vrp/defs/ErrorCode.h"
#include "mtkcam-interfaces/taskmgr/CentralTaskMgr.h"

// don't enable ATRACE for NSCam::JobQueue
#define _MTK_CAMERA_UTILS_STD_JOBQUEUE_TRACE_ 0

#ifdef LOG_TAG
  #pragma push_macro("LOG_TAG")
  #undef LOG_TAG

  #define LOG_TAG "VRP-BASE"
  #include "mtkcam-interfaces/utils/std/JobQueue.h"  // NSCam::JobQueue
  #undef LOG_TAG

  #pragma pop_macro("LOG_TAG")
#else
  #define LOG_TAG "VRP-BASE"
  #include "mtkcam-interfaces/utils/std/JobQueue.h"  // NSCam::JobQueue
  #undef LOG_TAG
#endif





namespace NSCam {
namespace Vrp {

/**
 * State machine states of VideoReprocPipe. The VideoReprocPipe state machine
 * is:
 *  @dot
 *    digraph statemachine {
 *      rankdir=LR
 *      node [fontname=Helvetica, fontsize=9];
 *
 *      stIdle [ label="IDLE" ];
 *      stConf [ label="CONFIGUED" ];
 *      stReady [ label="READY" ];
 *      stRunning [ label="RUNNING" ];
 *
 *      stIdle->stConf       [ label = "VideoReprocPipe::config" ];
 *      stConf->stConf       [ label = "VideoReprocPipe::config" ];
 *
 *      stConf->stReady      [ label = "VideoReprocPipe::init" ];
 *
 *      stReady->stRunning   [ label = "VideoReprocPipe::start" ];
 *
 *      stRunning->stReady   [ label = "VideoReprocPipe::stop" ];
 *
 *      stReady->stReady     [ label = "VideoReprocPipe::enque" ];
 *      stRunning->stRunning [ label = "VideoReprocPipe::enque" ];
 *
 *      stRunning->stRunning [ label = "VideoReprocPipeBase::deque" ];
 *
 *      stReady->stReady     [ label = "VideoReprocPipe::flush"];
 *      stRunning->stRunning [ label = "VideoReprocPipe::flush"];
 *
 *      stReady->stIdle      [ label = "VideoReprocPipe::uninit"];
 *    }
 *  @enddot
 *  @sa See also `ACTION`.
 *
 */
enum STATE {
  INVALID = -1,  ///< Invalid state, indicates the action is not valid.
  IDLE = 0,      ///< Indicates to idle state, VideoReprocPipe's default state.
  CONFIGURED,    ///< State after invoked VideoReprocPipe::config successfully.
  READY,         ///< State after invoked VideoReprocPipe::init successfully.
  RUNNING,       ///< State after invoked VideoReprocPipe::start successfully.
  COUNT_STATE    ///< For counting maximum value of state eumeration, no use
                 ///< to user
};

/**
 * The action enumerations of VideoReprocPipe's state machine.
 *  @sa See also `STATE`.
 */
enum ACTION {
  CONFIG,  ///< Action of VideoReprocPipe::config
  INIT,    ///< Action of VideoReprocPipe::init
  START,   ///< Action of VideoReprocPipe::start
  STOP,    ///< Aciton of VideoReprocPipe::stop
  ENQUE,   ///< Action of VideoReprocPipe::enque
  DEQUE,   ///< Action of VideoReprocPipeBase::deque
  FLUSH,   ///< Action of VideoReprocPipe::flush
  UNINIT,  ///< Action of VideoReprocPipe::uninit
  COUNT_ACTION
};

constexpr int STATE_MACHINE[COUNT_ACTION][COUNT_STATE] = {
  // Action 'CONFIG': valid when state is 'IDLE' or 'CONFIGURED'. Supports
  //                  reconfigure.
  // Valid transitions:
  //   'IDLE (0)' --> 'CONFIGURED'
  //   'CONFIGURED (1)' --> 'CONFIGURED'
  { CONFIGURED, CONFIGURED, -1, -1 },

  // Action 'INIT':
  // Valid transitions:
  //   'CONFIGURED (1)' --> 'READY'
  { -1, READY, -1, -1 },

  // Action 'START': only valid after VideoReprocPipe has been initialized or
  //                 stopped, transits state to 'RUNNING'.
  // Valid transitions:
  //   'READY (2)' --> 'RUNNING'
  { -1, -1, RUNNING, -1},

  // Action 'STOP': only valid while starting VideoReprocPipe, transits state
  //                to 'READY'.
  // Valid transitions:
  //   'RUNNING (3)' --> 'READY'
  { -1, -1, -1, READY},

  // Action 'ENQUE': valid in READY and RUNNING, won't transit state.
  // Valid transitions:
  //   'READY (2)' --> 'READY'
  //   'RUNNING (3)' --> 'RUNNING'
  { -1, -1, READY, RUNNING},

  // Action 'DEQUE': only valid in 'RUNNING' for processing operations, won't
  //                 transit state.
  // Valid transitions:
  //   'RUNNING (3)' --> 'RUNNING'
  { -1, -1, -1, RUNNING},

  // Action 'FLUSH': flush pending Request, valid in state 'READY' and
  //                 'RUNNING', won't transit state.
  // Valid transitions:
  //   'READY (2)' --> 'READY'
  //   'RUNNING (3)' --> 'RUNNING'
  { -1, -1, READY, RUNNING},

  // Action 'UNINIT': uninitialize VideoReprocPipe, only valid when
  //                  VideoReprocPipe has been initialized and stopped.
  // Valid transitions:
  //   'READY (2)' --> 'IDLE'
  { -1, -1, IDLE, -1}
};

/**
 * This class provide functionalities of state machine in VideoReprocPipeBase.
 *  @sa For more detail of state machine, see also `STATE`.
 */
class StateMachine {
 public:
  /**
   * Check the given action is valid for transition.
   *  @return `true` for okay, `false` for invalid.
   */
  inline bool isValid(ACTION action) {
    std::lock_guard<std::mutex> l(mtx);
    if ((action >= COUNT_ACTION) ||
        (mCurrState <= INVALID || mCurrState >= COUNT_STATE))
      return false;
    return STATE_MACHINE[action][mCurrState] != INVALID;
  }

  /**
   * Transit state to the next state based on the given action. If the current
   * state doesn't match the given action, this method returns false.
   *  @param action The given action to transit.
   *  @return `true` for okay, `false` for invalid action.
   */
  inline bool transit(ACTION action) {
    std::lock_guard<std::mutex> l(mtx);
    // check the current state is valid for the given action
    if ((action >= COUNT_ACTION) ||
        (mCurrState <= INVALID || mCurrState >= COUNT_STATE))
      return false;
    int to = STATE_MACHINE[action][mCurrState];
    if (to < 0)   // invalid, don't transit state
      return false;
    // valid, update current state and return true
    mCurrState = to;
    return true;
  }

  /**
   * Get the current state.
   *  @return The current state, see also `NSCam::Vrp::STATE`.
   */
  inline int getCurrState() {
    std::lock_guard<std::mutex> l(mtx);
    return mCurrState;
  }

 private:
  std::mutex mtx;
  volatile int mCurrState = IDLE;
};

/**
 * This class provides basic functionalities for all derived VideoReprocPipe
 * classes, all derived classes should inherit this class to have the same
 * basic behaviors for example state machine (see `NSCam::Vrp::STATE`).
 *
 *  @note This class provides methods with postfix `*_locked` always requires
 *  a resource lock `VideoReprocPipeBase::mFuncLock` to make sure it is
 *  thread-safe.
 */
class VideoReprocPipeBase : public VideoReprocPipe {
 public:
  class BufferCache {
   public:
    void update(int32_t sensorId, std::shared_ptr<mcam::IImageBuffer>& meBuf) {
      std::lock_guard<std::mutex> lock(mMutex);
      mCache[sensorId] = meBuf;
    }

    std::shared_ptr<mcam::IImageBuffer> getPrev(int32_t sensorId) {
      std::lock_guard<std::mutex> lock(mMutex);
      if (mCache.count(sensorId)) {
        return mCache[sensorId];
      }
      return nullptr;
    }

    void flushCache() {
      std::lock_guard<std::mutex> lock(mMutex);
      mCache.clear();
    }

    void flushCache(int32_t sensorId) {
      std::lock_guard<std::mutex> lock(mMutex);
      if (mCache.count(sensorId)) {
        mCache.erase(sensorId);
      }
    }

   private:
    std::mutex mMutex;
    bool mActive = false;
    std::unordered_map<int32_t, std::shared_ptr<mcam::IImageBuffer>> mCache;
  };

 public:
  VideoReprocPipeBase() = default;
  virtual ~VideoReprocPipeBase();

 public:  // Implementation of VideoReprocPipe interfaces
  int enque(const std::shared_ptr<Request>& req) override;
  int enque(std::shared_ptr<Request>&& req) override;
  int uninit() override;
  std::shared_ptr<VideoReprocPipe::ResultCallback> registerResultCallback(
      const std::shared_ptr<VideoReprocPipe::ResultCallback>& cb) override;

  std::shared_ptr<VideoReprocPipe::ResultCallback> registerResultCallback(
      std::shared_ptr<VideoReprocPipeBase::ResultCallback>&& cb) override;


 protected:  // VideoReprocPipeBase implementation
  /**
   * Dequeue a Request from request queue. May be `nullptr`, derived classes
   * have to check it.
   * @return Request for processing, if request queue has been invalidated,
   * this method returns `nullptr` immediately.
   * @note This method is thread-safe, derived class can override it.
   */
  virtual std::shared_ptr<Request> deque();

  virtual void processRequest(std::shared_ptr<Request>&& request) {}

  /**
   * Wait for available request coming.
   * @return `true` means having available request, `false` indicates to the
   * request queue has been invalidated.
   * @note This method is thread-safe.
   */
  bool waitForRequest();

  /**
   * Flush request queue and callback `Response::IGNORED` response using
   * caller's thread.
   * @note This method is thread-safe
   */
  void flushQueue();

  /**
   * To use callback thread to callback the given `resp`. If no callback thread
   * started, this method returns -E_INVALID_STATE.
   *
   *  @param resp Response instance to pass to caller.
   *  @return `E_OK` for succeed, return `-E_INVALID_STATE` if callback thread
   *  hasn't been started yet.
   */
  int onRequestProcessed(std::shared_ptr<Response>&& resp);

  /**
   * To use callback thread to callback a func. If no caller thread started,
   * this method returns -E_INVALID_STATE.
   *
   *  @param func A function object to be invoked within critical section of
   *  `mCallback` instance. Caller has to check the function object's
   *  argument `cb`, it might be `nullptr` if no one register
   *  `VideoReprocPipe::ResultCallback` to VRP.
   *  @return `E_OK` for succeed, return `-E_INVALID_STATE` if callback thread
   *  hasn't been started yet.
   */
  inline int onRequestProcessed(
      std::function<void(VideoReprocPipe::ResultCallback* cb)>&& func) {
    std::lock_guard<std::mutex> l(mCallbackThread.mx);
    if (cc_unlikely(mCallbackThread.jq == nullptr)) {
      return -E_INVALID_STATE;
    }

    // create a job to callback job queue
    auto job = [f = std::move(func), this]() mutable {
      std::lock_guard<std::mutex> lk(mCallbackMx);
      f(mCallback.get());
    };

    CTM::CentralTaskMgr::asyncPost(mCallbackThread.jq, std::move(job));

    return E_OK;
  }

  /**
   * Start the callback thread
   *  @return E_OK indicates to started successfully, -E_INVALID_STATE indicates
   *  the callback thread has been already started and this method do nothing.
   */
  inline int startCallbackThread() {
    if (!mUseCallbackThread)
      return E_OK;

    std::lock_guard<std::mutex> l(mCallbackThread.mx);
    if (mCallbackThread.jq != nullptr)
      return -E_INVALID_STATE;
    mCallbackThread.jq = CTM::CentralTaskMgr::createQueue(
                            CTM::CentralTaskMgr::QueueParam(
                              std::string("vrp-callback"), CTM::kGlobalSerial));
    return E_OK;
  }

  /**
   * Stop the callback thread, wait until all callback has been invoked.
   *  @return E_OK indciates to stopped the thread, -E_INVALID_STATE indicates
   *  the callback thread was already stopped and this method do nothing.
   */
  inline int stopCallbackThread() {
    if (!mUseCallbackThread)
      return E_OK;

    std::lock_guard<std::mutex> l(mCallbackThread.mx);
    if (cc_unlikely(mCallbackThread.jq == nullptr))
      return -E_INVALID_STATE;

    mCallbackThread.jq = nullptr;
    return E_OK;
  }

  /**
   * Validate the given action in current state.
   *  @param nextAction The action to be validated.
   *  @return `E_OK` for valid that the given action `nextAction` is valid in
   *  the current state.
   *  @note This method is *NOT* thread-safe, and need to be protected by
   *  `VideoReprocPipeBase::mFuncLock`.
   */
  inline int validState_locked(ACTION nextAction) {
    return (mStateMachine.isValid(nextAction)) ? E_OK : -E_INVALID_STATE;
  }

  /**
   * Transit state by the given action.
   *  @return `E_OK` for succeed, `-E_INVALID_STATE` indicates to not valid
   *  state for the given action.
   *  @note This method is *NOT* thread-safe, and need to be protected by
   *  `VideoReprocPipeBase::mFuncLock`.
   */
  inline int transitState_locked(ACTION nextAction) {
    if (cc_likely(mStateMachine.transit(nextAction)))
      return E_OK;

    return -E_INVALID_STATE;
  }

  /**
   * Enqueue a Request to request queue.
   *  @param req `std::shared_ptr` contained a Request instance.
   *  @return `E_OK` for okay, returns `-E_INVALID_STATE` if the request queue
   *  has been invalidated.
   *  @note This method is *NOT* thread-safe, and need to be protected by
   *  `VideoReprocPipeBase::mFuncLock`.
   */
  inline int enque_locked(std::shared_ptr<Request>&& req) {
    mRequestCount.fetch_add(1, std::memory_order_relaxed);
    CTM::CentralTaskMgr::asyncPost(
      mProcessQueue,
      [this, req]() mutable {
        processRequest(std::move(req));
        mRequestCount.fetch_sub(1, std::memory_order_relaxed);
      });

    return E_OK;
  }

  /**
   * Pop a Request from request queue (FIFO), if request queue was
   * invalidated, this method returns `nullptr` immediately.
   *  @return Shared Request instance, may be `nullptr` if request queue has
   *  been invalidated.
   *  @note This method is *NOT* thread-safe and need be protected by
   *  `VideoReprocPipeBase::mFuncLock`.
   */
  inline std::shared_ptr<Request> deque_locked() {
    std::unique_lock<std::mutex> lk(mRequestQ.lock);
    if (mRequestQ.isInvalidated)
      return nullptr;

    if (cc_unlikely(mRequestQ.queue.empty()))
      return nullptr;

    auto req = std::move(mRequestQ.queue.front());
    mRequestQ.queue.pop_front();
    mRequestQ.cond.notify_all();
    return req;
  }

  /**
   * Validate reuqest queue and trigger wait condition.
   *  @note This method is *NOT* thread-safe, and need to be protected by
   *  `VideoReprocPipeBase::mFuncLock`.
   */
  inline void validateRequestQueue_locked() {
    {
      std::lock_guard<std::mutex> l(mRequestQ.lock);
      mRequestQ.isInvalidated = false;
    }
    mRequestQ.cond.notify_all();
  }

  /**
   * Invalidates request queue and trigger wait condition.
   *  @note This method is *NOT* thread-safe, and need to be protected by
   *  `VideoReprocPipeBase::mFuncLock`.
   */
  inline void invalidateRequestQueue_locked() {
    {
      std::lock_guard<std::mutex> l(mRequestQ.lock);
      mRequestQ.isInvalidated = true;
    }
    mRequestQ.cond.notify_all();
  }

 protected:
  std::recursive_mutex mFuncLock;  ///< Resource lock for public methods.

  bool mUseCallbackThread = true;

  std::shared_ptr<CTM::TaskQueue> mProcessQueue;

 private:
  /// Resource lock to protected VideoReprocPipeBase::mCallback.
  mutable std::mutex mCallbackMx;

  /**
   * Stored VideoReprocPipe::ResultCallback instance which registered FROM
   * caller.
   *  @sa See also `VideoReprocPipe::registerResultCallback`.
   */
  std::shared_ptr<ResultCallback> mCallback;

  struct {
    std::shared_ptr<CTM::TaskQueue> jq;
    mutable std::mutex mx;
  } mCallbackThread;

 private:
  StateMachine mStateMachine;
  std::shared_ptr<CTM::TaskHandle> mLastTask;
  std::atomic<int> mRequestCount;

  struct {
    mutable std::mutex lock;
    std::condition_variable cond;
    std::deque<std::shared_ptr<Request>> queue;
    volatile bool isInvalidated = false;
  } mRequestQ;
};
};  // namespace Vrp
};  // namespace NSCam
#endif  // FEATURE_VRP_INC_VIDEOREPROCPIPEBASE_H_

