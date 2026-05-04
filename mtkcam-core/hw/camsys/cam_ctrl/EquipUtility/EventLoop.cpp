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

#define LOG_TAG "MtkCam/CamCtrl"

#include "../../../../hw/camsys/cam_ctrl/EquipUtility/EventLoop.h"

#include <memory>

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
namespace NSCam {
namespace camsys {
namespace camctrl {

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
// EvtResponse
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

/******************************************************************************
 *
 ******************************************************************************/
void EvtResponse::run(EvtMsg evtMsg) {
  LL3("id(%d)", id());
  U_if(mID != evtMsg.mEvt) return;
  std::unique_lock<std::mutex> _l(mLock);
  mMsg = evtMsg.mMsg;
  LL3("goto-exe");
  CAM_TRACE_F_LV_BEGIN(mbTraceDebug, "EvtResponse::exe", evtMsg.mEvt);
  exe();
  CAM_TRACE_F_LV_END();
  LL3("back-exe");
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
// EventLoop::EvtExe
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

/******************************************************************************
 *
 ******************************************************************************/
bool EventLoop::EvtExe::execution(void) {
  U_if(!mpEvtLoop) return false;
  return mpEvtLoop->running();
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
// EventLoop
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

/******************************************************************************
 *
 ******************************************************************************/
void EventLoop::init(void) {
  clear();
  mspEvtThd.reset();
  mspEvtThd = std::make_shared<AlterableThread>(mLog, "CamCtrl_EvtLoop",
                                                CAM_NV_EVTLOOP);  // cfgNice()
  L_if(mspEvtThd && mspEvtExe) mspEvtThd->cfgExecution(mspEvtExe);
}

/******************************************************************************
 *
 ******************************************************************************/
void EventLoop::uninit(void) {
  mspEvtThd.reset();
  clear();
}

/******************************************************************************
 *
 ******************************************************************************/
void EventLoop::enterThread(void) {
  L_if(mspEvtThd) mspEvtThd->enter();
}

/******************************************************************************
 *
 ******************************************************************************/
void EventLoop::exitThread(void) {
  L_if(mspEvtThd) mspEvtThd->exit();
}

/******************************************************************************
 *
 ******************************************************************************/
void EventLoop::startLoop(void) {
  L_if(mspEvtThd) mspEvtThd->start();
}

/******************************************************************************
 *
 ******************************************************************************/
void EventLoop::stopLoop(void) {
  insertEvtMsg(CAM_EVT_EXIT);
  L_if(mspEvtThd) mspEvtThd->stop();
}

/******************************************************************************
 *
 ******************************************************************************/
EventLoop& EventLoop::del(CAM_EVT evt) {
  return set(nullptr, evt);
}

/******************************************************************************
 *
 ******************************************************************************/
EventLoop& EventLoop::set(NSCam::camsys::camctrl::EvtResponse* pEvt,
                          CAM_EVT evt) {  // NULL for clear
  LL1("evt(%d) pEvt(%p) id(%d)", evt, pEvt,
      (pEvt != nullptr) ? pEvt->id() : -1);
  if (evt == CAM_EVT_MAX) {  // evt auto decided by EvtResponse.id()
    if (pEvt == nullptr)
      return *(this);
    else
      evt = pEvt->id();
  }
  std::lock_guard<std::mutex> _l(mEvtTableLock);
  if (evt < CAM_EVT_MAX && evt >= 0)
    maEvtTable[evt] = pEvt;
  return *(this);
}

/******************************************************************************
 *
 ******************************************************************************/
EventLoop& EventLoop::delAlt(CAM_EVT evt) {
  return setAlt(nullptr, evt);
}

/******************************************************************************
 *
 ******************************************************************************/
EventLoop& EventLoop::setAlt(NSCam::camsys::camctrl::EvtResponse* pEvt,
                             CAM_EVT evt) {
  // pEvt == NULL for clear
  LL1("evt(%d) id(%d)", evt, (pEvt != nullptr) ? pEvt->id() : -1);
  if (evt == CAM_EVT_MAX) {  // evt auto decided by EvtResponse.id()
    if (pEvt == nullptr)
      return *(this);
    else
      evt = pEvt->id();
  }
  std::lock_guard<std::mutex> _l(mEvtAltTableLock);
  if (evt < CAM_EVT_MAX && evt >= 0)
    maEvtAltTable[evt] = pEvt;
  return *(this);
}

/******************************************************************************
 *
 ******************************************************************************/
void EventLoop::clear(void) {
  {
    std::lock_guard<std::mutex> _l(mLock);
    mvEvtMsg.clear();
  }
  {
    std::lock_guard<std::mutex> _l(mEvtTableLock);
    ::memset(maEvtTable, 0, sizeof(maEvtTable));
  }
  {
    std::lock_guard<std::mutex> _l(mEvtAltTableLock);
    ::memset(maEvtAltTable, 0, sizeof(maEvtAltTable));
  }
}

/******************************************************************************
 *
 ******************************************************************************/
void EventLoop::setPassive(void) {
  mspEvtExe.reset();
  mspEvtThd.reset();
  clear();
  mbPassive.store(true, std::memory_order_release);
}

/******************************************************************************
 *
 ******************************************************************************/
bool EventLoop::running(void) {
  EvtMsg evt_msg;
  while (getEvtMsg(evt_msg)) {
    LL3("evt_msg.mEvt(%d)", evt_msg.mEvt);
    if (evt_msg.mEvt < CAM_EVT_MAX && evt_msg.mEvt >= 0) {
      NSCam::camsys::camctrl::EvtResponse* pEvtExe = nullptr;
      {
        std::lock_guard<std::mutex> _l(mEvtAltTableLock);
        pEvtExe = maEvtAltTable[evt_msg.mEvt];
        LL3("AltTable[%d] pEvtExe:%p", evt_msg.mEvt, pEvtExe);
      }
      if (pEvtExe == nullptr) {
        std::lock_guard<std::mutex> _l(mEvtTableLock);
        pEvtExe = maEvtTable[evt_msg.mEvt];
        LL3("EvtTable[%d] pEvtExe:%p", evt_msg.mEvt, pEvtExe);
      }
      //
      if (pEvtExe != nullptr) {
        pEvtExe->run(evt_msg);
      }
    } else {  // CAM_EVT_EXIT
      break;
    }
  }
  return false;
}

/******************************************************************************
 *
 ******************************************************************************/
bool EventLoop::getEvtMsg(EvtMsg& evtMsg) {
  LL3("receive ...");
  std::unique_lock<std::mutex> _l(mLock);
  CAM_TRACE_F_BEGIN(LOG_LV1, "WaitEvtMsg", 0);
  while (!mCond.wait_for(_l, std::chrono::milliseconds(mkEvtMsgInvMs),
                         [&] { return (!mvEvtMsg.empty()); }))
    LL2("wait ... EvtMsg.size[%zu]", mvEvtMsg.size());
  CAM_TRACE_F_END();
  LL3("wait-OK ... EvtMsg.size[%zu]", mvEvtMsg.size());
  evtMsg = mvEvtMsg.front();
  CAM_TRACE_F_BEGIN(LOG_LV1, "GotEvtMsg", evtMsg.mEvt);
  mvEvtMsg.pop_front();
  CAM_TRACE_F_END();
  return true;
}

/******************************************************************************
 *
 ******************************************************************************/
void EventLoop::queEvtMsg(bool const& front,
                          CAM_EVT const& evt,
                          intptr_t const& msg0,
                          intptr_t const& msg1,
                          intptr_t const& msg2,
                          intptr_t const& msg3) {
  {
    std::lock_guard<std::mutex> _l(mLock);
    LL3("Front[%d] evt(%d) msg(x%zx,x%zx,x%zx,x%zx)", front, evt, msg0, msg1,
        msg2, msg3);
    if (front)
      mvEvtMsg.push_front(EvtMsg(evt, EvtMsg::Msg(msg0, msg1, msg2, msg3)));
    else
      mvEvtMsg.push_back(EvtMsg(evt, EvtMsg::Msg(msg0, msg1, msg2, msg3)));
  }
  mCond.notify_all();
}

/******************************************************************************
 *
 ******************************************************************************/
void EventLoop::runEvtMsg(CAM_EVT const& evt,
                          intptr_t const& msg0,
                          intptr_t const& msg1,
                          intptr_t const& msg2,
                          intptr_t const& msg3) {
  EvtMsg evt_msg(evt, EvtMsg::Msg(msg0, msg1, msg2, msg3));
  NSCam::camsys::camctrl::EvtResponse* pEvtExe = nullptr;
  if ((evt_msg.mEvt < CAM_EVT_MAX) && (evt_msg.mEvt >= 0)) {
    std::lock_guard<std::mutex> _l(mEvtTableLock);
    pEvtExe = maEvtTable[evt_msg.mEvt];
    LL3("EvtTable[%d] pEvtExe:%p", evt_msg.mEvt, pEvtExe);
  }
  L_if(pEvtExe != nullptr) return pEvtExe->run(evt_msg);
  LL0("NO-EXE evt(%d) msg(x%zx,x%zx,x%zx,x%zx)", evt, msg0, msg1, msg2, msg3);
}

};  // namespace camctrl
};  // namespace camsys
};  // namespace NSCam
