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

#ifndef HW_CAMSYS_REQUEST_REGULATOR_CONTSTTREGULATOR_H_
#define HW_CAMSYS_REQUEST_REGULATOR_CONTSTTREGULATOR_H_

#include <IRequestRegulator.h>

#include <semaphore.h>
#include <atomic>
#include <mutex>
#include <thread>
#include <utility>
#include <vector>
#include <memory>
#include <array>
#include <cassert>

#define SENSOR_SET_DEADLINE_MS (18)
#define SENSOR_SET_DEADLINE_MS_STAGGER (23)
#define SENSOR_SET_DEADLINE_MS_60FPS (6)

#define TRIGGER_DUE_SOF_COUNT_NORMAL (1)
#define TRIGGER_DUE_SOF_COUNT_60FPS (1)
#define TRIGGER_DUE_SOF_COUNT_STAGGER (1)

using std::atomic;
using std::mutex;
using std::pair;
using std::shared_ptr;
using std::vector;
using NSCam::camsys::camctrl::IEvtListener;

/******************************************************************************
 *
 ******************************************************************************/
class ContSttRegulator : public IRequestRegulator {
/* This Lock-Free Queue is only for Single-Producer Single-Consumer
 * Due to being implemented by ring-buffer via std::array
 * Size should be given under construction
 */
template <typename T, size_t m_maxQsize>
class LockFreeQueue {
 public:
  LockFreeQueue() {}
  LockFreeQueue(const LockFreeQueue&) = delete;
  LockFreeQueue(LockFreeQueue&&) = delete;

  ~LockFreeQueue() {}

  bool empty() const noexcept {
    const size_t cur_readpos = m_readpos.load();
    const size_t cur_writepos = m_writepos.load();

    return (cur_readpos == cur_writepos);
  }

  bool push(const T& element) {
    const size_t old_writepos = m_writepos.load();
    const size_t cur_readpos = m_readpos.load();
    const size_t new_writepos = getNextIdx(old_writepos);
    if (new_writepos == cur_readpos) {
      return false;
    }

    m_ringQueue[old_writepos] = element;
    m_writepos.store(new_writepos);
    return true;
  }

  bool pop(T& element) {
    // Empty check within pop() for double-confirm
    if (empty()) {
      return false;
    }
    const size_t cur_readpos = m_readpos.load();
    element = std::move(m_ringQueue[cur_readpos]);
    m_readpos.store(getNextIdx(cur_readpos));
    return true;
  }

  const T& peek() {
    const size_t cur_readpos = m_readpos.load();
    return m_ringQueue[cur_readpos];
  }

  void clear() noexcept {
    const size_t cur_readpos = m_readpos.load();
    const size_t cur_writepos = m_writepos.load();
    if (cur_readpos != cur_writepos) {
      m_readpos.store(cur_writepos);
    }
  }

  size_t size() const noexcept {
    const size_t cur_readpos = m_readpos.load();
    const size_t cur_writepos = m_writepos.load();

    size_t size = 0;
    if (cur_writepos < cur_readpos) {
      size = m_maxQsize - cur_readpos + cur_writepos;
    } else if (cur_writepos > cur_readpos) {
      size = cur_writepos - cur_readpos;
    }

    return size;
  }

  size_t getBeginIdx() {
    return m_readpos.load();
  }

  size_t getEndIdx() {
    return m_writepos.load();
  }

  size_t getNextIdx(size_t idx) {
    return (++idx < m_maxQsize) ? idx : 0;
  }

  size_t getPrevIdx(size_t idx) {
    if (idx == 0 || idx >= m_maxQsize)
      return (m_maxQsize - 1);
    else
      return (idx - 1);
  }

  T& at(size_t idx) {
    return (idx < m_maxQsize) ?
           m_ringQueue[idx] :
           m_ringQueue[(m_maxQsize - 1)];
  }

 private:
  std::array<T, m_maxQsize> m_ringQueue;
  std::atomic<size_t> m_readpos = {0};
  std::atomic<size_t> m_writepos = {0};
};

 public:
  friend class SigTimer;
  struct request_event {
    uint32_t event_id;
    int32_t sof_idx;
    bool try_alt;
    uint64_t request_id = 0;

    request_event() : event_id(0), sof_idx(-1), try_alt(false) {}

    explicit request_event(uint32_t _event_id)
        : event_id(_event_id), sof_idx(-1), try_alt(false), request_id(0) {}

    request_event(uint32_t _event_id, int32_t _sof_idx, bool _try_alt)
        : event_id(_event_id), sof_idx(_sof_idx), try_alt(_try_alt),
          request_id(0) {}

    request_event(uint32_t _event_id, int32_t _sof_idx, bool _try_alt,
                  uint64_t _req_id)
        : event_id(_event_id), sof_idx(_sof_idx), try_alt(_try_alt),
          request_id(_req_id) {}
  };
  class SofState {
   public:
    atomic<int32_t> m_sof_idx;
    atomic<bool> m_is_enqed;
    atomic<bool> m_is_req_enrolled;
    atomic<bool> m_is_setting_ready;

    SofState() : m_sof_idx(-1),
      m_is_enqed(false),
      m_is_req_enrolled(false),
      m_is_setting_ready(false)
      {}

    explicit SofState(SofState const& lhs):
      m_sof_idx(lhs.m_sof_idx.load()),
      m_is_enqed(lhs.m_is_enqed.load()),
      m_is_req_enrolled(lhs.m_is_req_enrolled.load()),
      m_is_setting_ready(lhs.m_is_setting_ready.load())
      {}

    virtual ~SofState() = default;

    void reset() {
      m_sof_idx = -1;
      m_is_enqed = false;
      m_is_req_enrolled = false;
      m_is_setting_ready = false;
    }
  };
  class Request {
   public:
    int64_t id = 0;
    int32_t sof_idx = -1;
    uint8_t sof_counter = 0;
    virtual ~Request() = default;
  };
  enum RegulatorStage {
    kRegStageNone = 0,
    kRegStageInit,
    kRegStageConfig,
    kRegStageStart
  };
  class SigTimer {
    typedef void (ContSttRegulator::*sig_handler)();
   public:
    explicit SigTimer(ContSttRegulator* _regulator, int32_t _sensor_id) :
      m_regulator(_regulator),
      m_sensor_id(_sensor_id),
      m_time_ms(0),
      m_timer(0) {}
    ~SigTimer() = default;
    bool init(int policy);
    bool config(uint32_t time_ms, sig_handler handle_sig_func);
    bool start();
    bool stop();
    bool unInit();
   private:
    static void HandleSigWrapper(sigval_t sig);
    ContSttRegulator* m_regulator;
    int32_t m_sensor_id = -1;
    std::mutex m_timer_mtx;
    timer_t m_timer;
    uint32_t m_time_ms;
    sig_handler m_handle_sig_func = nullptr;
  };

 public:
  explicit ContSttRegulator(IRequestRegulator::ID id, int32_t sensor_id);
  virtual ~ContSttRegulator() = default;

 public:
  virtual IRequestRegulator::ID id(void) { return m_id; }
  //
  virtual void open(void);
  virtual void close(void);
  //
  virtual void init(void);
  virtual void uninit(void);
  //
  virtual bool config(IRequestProcedure* p_proc, intptr_t data = 0);
  virtual bool config(IRequestCondition* p_cond, intptr_t data = 0);
  //
  virtual void start(void);
  virtual void stop(void);
  //
  virtual void resume(void);
  //
  virtual void enrollRequest(int64_t const& req_id, intptr_t data = 0);
  virtual void informReady(int64_t const& req_id, intptr_t data = 0);
  virtual void informCount(int32_t count);
  /**
   * @brief for CamCtrl to notify regulator of Abandon Mode
   * @param
   * @return
   */
  virtual void notifyAbandon(void);
  //
  virtual bool available(void);
//
#if 0
    virtual bool        sendCmd(IRequestRegulator::CMD const cmd,
                            intptr_t arg1 = 0, intptr_t arg2 = 0,
                            intptr_t arg3 = 0, intptr_t arg4 = 0);
#endif
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  IEvtListener API.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  virtual void signal(std::unique_ptr<IEvtListener::Msg>&& msg);

 private:
  virtual void changeThreadSetting(char* thread_name, bool is_real_time);
  virtual void* onEventThreadLoop();

 private:
  void doFrameStart(void);
  void doHintEnQ(int32_t sof_idx, bool on_ready, bool try_alt,
                 uint64_t event_req_id);
  void updateCurrentSof(int32_t sof_idx);
  /*
   * Mark request has been enrolled in current sof
   */
  void markSofReqEnrolled(int32_t sof_idx);
  void markSofEnqued(int32_t sof_idx);
  size_t getRequestSetSizeWithLock(void);
  void updateSofCounter();
  void changeDueSetting();
  void HandleDue();

 private:
  IRequestRegulator::ID m_id;
  IRequestProcedure* m_procedure;
  IRequestCondition* m_condition;
  RegulatorStage m_stage = kRegStageNone;
  std::thread m_event_thread;
  int32_t m_log_en;
  std::atomic<bool> m_event_thread_enable;
  std::atomic<bool> m_event_thread_running;
  std::mutex m_lock;
  std::mutex m_event_mutex;

  SofState m_curr_sof;
  bool m_trigger_enq_on_sof;
  bool m_trigger_enq_on_due;
  LockFreeQueue<Request, 100> m_request_set;
  vector<request_event> m_event_set;
  std::atomic<uint32_t> m_processed_count;
  uint32_t m_available_enque;
  sem_t m_sem_event;
  std::atomic<int32_t> m_enq_diff = 0;
  //
  pid_t event_thread_tid = 0;
  //
  int32_t m_sensor_id = -1;
  SigTimer m_due_timer;
  std::atomic<int32_t> m_scenario = -1;
  std::atomic<uint8_t> m_trig_due_sof_count = TRIGGER_DUE_SOF_COUNT_NORMAL;
  std::atomic<bool> m_sof_enq_pad = false;
  std::atomic<uint32_t> m_sensor_long_exp_ms = 33;
};
#endif  // HW_CAMSYS_REQUEST_REGULATOR_CONTSTTREGULATOR_H_
