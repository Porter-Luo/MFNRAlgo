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

#ifndef HW_CAMSYS_REQUEST_REGULATOR_STTREGULATOR_H_
#define HW_CAMSYS_REQUEST_REGULATOR_STTREGULATOR_H_

#include <IRequestRegulator.h>

#include <semaphore.h>
#include <mutex>
#include <thread>
#include <utility>
#include <vector>
#include <memory>

using std::mutex;
using std::pair;
using std::vector;

/******************************************************************************
 *
 ******************************************************************************/
class SttRegulator : public IRequestRegulator {
 public:
  struct request_event {
    uint32_t event_id;
    bool try_alt;
    uint64_t request_id = 0;

    request_event() : event_id(0), try_alt(false), request_id(0) {}

    explicit request_event(uint32_t _event_id)
        : event_id(_event_id), try_alt(false), request_id(0) {}

    request_event(uint32_t _event_id, bool _try_alt)
        : event_id(_event_id), try_alt(_try_alt), request_id(0) {}

    request_event(uint32_t _event_id, bool _try_alt, uint64_t _req_id)
        : event_id(_event_id), try_alt(_try_alt), request_id(_req_id) {}
  };
  class Request {
   public:
    int64_t id = 0;
    bool is_3a_ready = false;
    uint64_t time_stamp = 0;
    virtual ~Request() = default;
  };
  enum RegulatorStage {
    kRegStageNone = 0,
    kRegStageInit,
    kRegStageConfig,
    kRegStageStart
  };

 public:
  explicit SttRegulator(IRequestRegulator::ID id);
  virtual ~SttRegulator() = default;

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
  virtual void resume(void) {return;}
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
  virtual void signal(std::unique_ptr<IEvtListener::Msg>&& msg) {return;}

 private:
  virtual void changeThreadSetting(char* thread_name);
  virtual void* onThreadLoop();
  virtual void* onDueThreadLoop();
  virtual void* onEventThreadLoop();

 private:
  void doFrameStart(void);
  void doHintEnQ(bool on_ready, bool try_alt, uint64_t event_req_id);
  size_t getRequestSetSizeWithLock(void);

 private:
  IRequestRegulator::ID m_id;
  IRequestProcedure* m_procedure;
  IRequestCondition* m_condition;
  IRequestProcedure::IEvtListener* m_sof_listener;  // wait SOF
  RegulatorStage m_stage = kRegStageNone;
  std::thread m_thread;
  std::thread m_due_thread;
  std::thread m_event_thread;
  int32_t m_log_en;
  std::atomic<bool> m_thread_enable;
  std::atomic<bool> m_thread_running;
  std::atomic<bool> m_due_thread_enable;
  std::atomic<bool> m_due_thread_running;
  std::atomic<bool> m_event_thread_enable;
  std::atomic<bool> m_event_thread_running;
  std::mutex m_lock;
  std::mutex m_request_mutex;
  std::mutex m_event_mutex;
  std::mutex m_sof_mutex;
  std::mutex m_enq_diff_mutex;
  bool m_trigger_enq_on_sof;
  bool m_trigger_enq_on_due;
  vector<Request> m_request_set;
  vector<request_event> m_event_set;
  uint32_t m_processed_count;
  uint32_t m_available_enque;
  sem_t m_sem_event;
  int32_t m_enq_diff = 0;
  //
  pid_t thread_tid = 0;
  pid_t due_thread_tid = 0;
  pid_t event_thread_tid = 0;
};
#endif  // HW_CAMSYS_REQUEST_REGULATOR_STTREGULATOR_H_
