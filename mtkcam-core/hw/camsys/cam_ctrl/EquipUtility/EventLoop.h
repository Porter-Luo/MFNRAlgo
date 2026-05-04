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

#ifndef HW_CAMSYS_CAM_CTRL_EQUIPUTILITY_EVENTLOOP_H_
#define HW_CAMSYS_CAM_CTRL_EQUIPUTILITY_EVENTLOOP_H_

#include <deque>
#include <memory>

#include "../../../../hw/camsys/cam_ctrl/EquipUtility/Utilities.h"
#include "../Including/Unitization.h"

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
namespace NSCam {
namespace camsys {
namespace camctrl {

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

/******************************************************************************
 *
 ******************************************************************************/
class EvtMsg {
 public:
  class Msg {
   public:
    Msg() : m0(0), m1(0), m2(0), m3(0) {}
    explicit Msg(intptr_t i0, intptr_t i1 = 0, intptr_t i2 = 0, intptr_t i3 = 0)
        : m0(i0), m1(i1), m2(i2), m3(i3) {}
    virtual ~Msg() = default;

   public:
    intptr_t m0 = 0;
    intptr_t m1 = 0;
    intptr_t m2 = 0;
    intptr_t m3 = 0;
  };

 public:
  EvtMsg(CAM_EVT evt, Msg msg) : mEvt(evt), mMsg(msg) {}
  EvtMsg() : mEvt(CAM_EVT_MAX), mMsg() {}
  virtual ~EvtMsg() = default;

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  Data Member.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:
  CAM_EVT mEvt = CAM_EVT_MAX;
  Msg mMsg;
};

/******************************************************************************
 *
 ******************************************************************************/
class EvtResponse {
 public:
  explicit EvtResponse(CAM_EVT id) : mID(id) { LL2("mID:%d", mID); }
  EvtResponse() = default;  // delete; //[TODO] check the mID assignment
  virtual ~EvtResponse() = default;

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  EvtResponse API.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  inline CAM_EVT id(void) {
    LL3("mID:%d", mID);
    return mID;
  }
  inline void setLog(LogInfo const& rLog) { mLog = rLog; /*SHOW_LOG_INFO;*/ }
  //
  virtual void run(EvtMsg evtMsg);
  MINT32 mbTraceDebug = NSCam::Utils::Properties::property_get_int32(
      "vendor.debug.camera.p1.enable_systrace_log", 0);
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  Data Member.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 protected:
  LogInfo mLog;
  CAM_EVT mID = CAM_EVT_MAX;
  mutable std::mutex mLock;
  EvtMsg::Msg mMsg;

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  Function Member.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 protected:
  virtual void exe(void) = 0;
};

/******************************************************************************
 *
 ******************************************************************************/
class EventLoop {
 public:
  class EvtExe : public AlterableThread::Execution {
   public:
    explicit EvtExe(EventLoop* pEvtLoop) : mpEvtLoop(pEvtLoop) {}
    EvtExe() = delete;  // must store raw-pointer as CTOR
    virtual ~EvtExe() = default;

    //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
    //  Function Member.
    //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
   protected:
    bool execution(void) override;  // AlterableThread::Execution

    //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
    //  Data Member.
    //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
   private:
    EventLoop* mpEvtLoop = nullptr;
  };

 public:
  friend class EventLoop::EvtExe;

 public:  // create thread-execution to shared-ptr with self-raw-ptr as CTOR
  EventLoop() { mspEvtExe = std::make_shared<EventLoop::EvtExe>(this); }
  virtual ~EventLoop() {
    mspEvtThd.reset();
    mspEvtExe.reset();
  }

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  EventLoop API.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  inline void setLog(LogInfo const& rLog) {
    mLog = rLog;
    L_if(mspEvtExe) mspEvtExe->cfgLog(mLog);  // SHOW_LOG_INFO;
  }
  //
  void init(void);
  void uninit(void);
  void enterThread(void);
  void exitThread(void);
  void startLoop(void);
  void stopLoop(void);
  //
  EventLoop& del(CAM_EVT evt);
  EventLoop& set(NSCam::camsys::camctrl::EvtResponse* pEvt,
                 CAM_EVT evt = CAM_EVT_MAX);
  EventLoop& delAlt(CAM_EVT evt);
  EventLoop& setAlt(NSCam::camsys::camctrl::EvtResponse* pEvt,
                    CAM_EVT evt = CAM_EVT_MAX);
  //
  inline void sendEvtMsg(CAM_EVT const& evt,
                         intptr_t const& msg0 = 0,
                         intptr_t const& msg1 = 0,
                         intptr_t const& msg2 = 0,
                         intptr_t const& msg3 = 0) {
    if (isPassive())
      return runEvtMsg(evt, msg0, msg1, msg2, msg3);
    queEvtMsg(false, evt, msg0, msg1, msg2, msg3);
  }
  inline void insertEvtMsg(CAM_EVT const& evt,
                           intptr_t const& msg0 = 0,
                           intptr_t const& msg1 = 0,
                           intptr_t const& msg2 = 0,
                           intptr_t const& msg3 = 0) {
    if (isPassive())
      return runEvtMsg(evt, msg0, msg1, msg2, msg3);
    queEvtMsg(true, evt, msg0, msg1, msg2, msg3);
  }
  //
  void clear(void);
  //
  void setPassive(void);
  inline bool isPassive(void) {
    return mbPassive.load(std::memory_order_acquire);
  }
  // if passive, getExeThread will return nullptr
  inline std::weak_ptr<AlterableThread> getExeThread(void) { return mspEvtThd; }
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  Function Member.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 protected:
  bool running(void);

 private:
  bool getEvtMsg(EvtMsg& evtMsg);
  void queEvtMsg(bool const& front,
                 CAM_EVT const& evt,
                 intptr_t const& msg0 = 0,
                 intptr_t const& msg1 = 0,
                 intptr_t const& msg2 = 0,
                 intptr_t const& msg3 = 0);
  void runEvtMsg(CAM_EVT const& evt,
                 intptr_t const& msg0 = 0,
                 intptr_t const& msg1 = 0,
                 intptr_t const& msg2 = 0,
                 intptr_t const& msg3 = 0);

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  Data Member.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 private:
  LogInfo mLog;
  mutable std::mutex mLock;
  std::condition_variable mCond;
  //
  NSCam::camsys::camctrl::EvtResponse* maEvtTable[CAM_EVT_MAX] = {nullptr};
  mutable std::mutex mEvtTableLock;
  //
  NSCam::camsys::camctrl::EvtResponse* maEvtAltTable[CAM_EVT_MAX] = {nullptr};
  mutable std::mutex mEvtAltTableLock;
  //
  std::deque<EvtMsg> mvEvtMsg;
  int32_t const mkEvtMsgInvMs = 100;  // 100ms
  //
  std::atomic<bool> mbPassive = false;
  mutable std::mutex mPassiveExeLock;
  //
  std::shared_ptr<AlterableThread> mspEvtThd = nullptr;
  std::shared_ptr<EventLoop::EvtExe> mspEvtExe = nullptr;
};

};  // namespace camctrl
};  // namespace camsys
};  // namespace NSCam

#endif  //  HW_CAMSYS_CAM_CTRL_EQUIPUTILITY_EVENTLOOP_H_
