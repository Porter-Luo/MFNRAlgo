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

#define LOG_TAG "MtkCam/P1NodeImp"

#include "./include/P1DeliverMgr.h"
//
#include <memory>
#include <vector>
//
#include "./include/Frame.h"
#include "./include/P1NodeImp.h"
#include "./include/InFlightFrameManager.h"
#include "mtkcam-interfaces/perfCtrl/ICam3PerfCtrl.h"

namespace NSCam {
namespace v3 {
namespace pipeline {
namespace NSP1Node {

P1DeliverMgr::P1DeliverMgr(std::shared_ptr<P1NodeImp> p1)
    : mwp1_helper(p1),
      mReadyGo(MFALSE),
      mbExit(MFALSE),
      mClassName(__FUNCTION__) {}

int32_t P1DeliverMgr::init() {
  std::lock_guard<std::mutex> l(mDeliverLock);
  mDeliverThd = std::make_unique<thread>(&P1DeliverMgr::deliverThread, this);
  return 0;
}

int32_t P1DeliverMgr::start() {
  {
    std::lock_guard<std::mutex> l(mDeliverLock);
    mReadyGo = MTRUE;
  }
  mCv.notify_one();
  return 0;
}

int32_t P1DeliverMgr::stop() {
  std::lock_guard<std::mutex> l(mDeliverLock);
  mReadyGo = MFALSE;
  return 0;
}

int32_t P1DeliverMgr::uninit() {
  {
    std::lock_guard<std::mutex> l(mDeliverLock);
    mbExit.store(MTRUE, std::memory_order_release);
  }
  mCv.notify_one();

  if (mDeliverThd->joinable()) {
    mDeliverThd->join();
  }
  return 0;
}

MVOID
P1DeliverMgr::deliverThread() {
  // set nice value
  struct sched_param sched_p;
  int policy = SCHED_RR;
  int priority = ::sched_get_priority_min(SCHED_RR);
  sched_p.sched_priority = priority;
  int ret = ::sched_setscheduler(0, policy, &sched_p);
  if (unlikely(ret != 0))
    MY_LOGW("sched_setscheduler cannot policy(%d) ret(%d)",
          policy, ret);
  ret = ::setpriority(PRIO_PROCESS, 0, priority);
  if (unlikely(ret != 0))
    MY_LOGW("setpriority cannot setpriority(%d) ret(%d)",
          NICE_CAMERA_P1_DEQUE, ret);

  { [[maybe_unused]] auto ret = pthread_setname_np(pthread_self(), "CAM_P2"); }
  mtkcam_perfctrl_set_affinity();

  auto sp1_helper = mwp1_helper.lock();
  if (unlikely(sp1_helper == nullptr)) {
    MY_LOGE("P1node lock fail");
    return;
  }

  while (1) {
    {
      std::unique_lock<std::mutex> l(mDeliverLock);
      if (!mReadyGo) {
        P1_DETAIL_LOGD(sp1_helper->mLogLevel, "wait ready go +");
        mCv.wait(l, [this] {
          return (mReadyGo || mbExit.load(std::memory_order_acquire));
        });
        P1_DETAIL_LOGD(sp1_helper->mLogLevel, "wait ready go -");
        if (mReadyGo)
          P1_BASIC_LOGI("Cam::%d deliver thread run", sp1_helper->getOpenId());
      }
    }
    if (mbExit.load(std::memory_order_acquire)) {
      P1_BASIC_LOGI("Cam::%d deliver thread exit", sp1_helper->getOpenId());
      break;
    }

    std::vector<std::shared_ptr<Frame>> vFrame;
    // need to dispatch frame in order
    while (1) {
      {  // wait available deliver frame, do not busy re-try
        sp1_helper->mInFlightMgr->dispatchTriggerWaiting();
      }
      {
        std::lock_guard<std::mutex> inflightLock(
            sp1_helper->mInFlightMgr->mQueLock);
        if (sp1_helper->mInFlightMgr->bIsDrained)
          break;
        auto& deliverMap = sp1_helper->mInFlightMgr->mQtable[ACTION::DEL];
        auto& dropMap = sp1_helper->mInFlightMgr->mQtable[ACTION::FLUSH];
        auto &recordVec = sp1_helper->mInFlightMgr->mReqInOrder;
        for (auto const& [id, frm] : dropMap) {
          P1_DETAIL_LOGD(sp1_helper->mLogLevel,
           "drop out-of-order id:%d, first:%d",
            id, sp1_helper->mInFlightMgr->mReqQue.front().first);
          if (sp1_helper->mInFlightMgr->checkFlushDispatchable(id, frm)) {
            auto itr = std::find(recordVec.begin(), recordVec.end(), id);
            if (itr != recordVec.end())
              recordVec.erase(itr);
            vFrame.push_back(frm);
          }
        }
        auto delMapSz = deliverMap.size();
        for (auto const& [id, category] : sp1_helper->mInFlightMgr->mReqQue) {
          if (delMapSz == 0)
            break;
          if (category == ACTION::DEL) {
            auto itr = recordVec.begin();
            if (!recordVec.empty() && id == *itr) {
              P1_DETAIL_LOGD(sp1_helper->mLogLevel, "in-order id (%d) zsl(%d)",
                             id, deliverMap[id]->mIsReprocessed);
              vFrame.push_back(deliverMap[id]);
              --delMapSz;
              recordVec.erase(recordVec.begin());
            } else if (deliverMap[id]->mIsReprocessed) {
              P1_DETAIL_LOGD(sp1_helper->mLogLevel, "zsl frame (%d)", id);
              vFrame.push_back(deliverMap[id]);
              --delMapSz;
              auto itR = std::find(recordVec.begin(), recordVec.end(), id);
              if (itR != recordVec.end())
                recordVec.erase(itR);
            } else {
              MY_LOGE("frame(%d) is not the first frame "
                      "to dispatch! The first is %d", id,
                      recordVec.empty()? -1 : *itr);
            }
          }
        }
        if (unlikely(vFrame.size() == 0)) {
          continue;
        }
      }
      for (size_t i = 0; i < vFrame.size(); i++) {
        std::shared_ptr<Frame> pFrame = vFrame[i];
        auto ret = sp1_helper->releaseFrame(vFrame[i]);
        {
          std::lock_guard<std::mutex> l(pFrame->mQueLock);
          pFrame->mbReadyDeque = true;
        }
        pFrame->mCv_deq.notify_all();
        if (ret != 0) {
          sp1_helper->mInFlightMgr->dump();
          MY_LOGE("frame release failed!");
          continue;
        }
        if (!pFrame->mbDispatchDone) {
          sp1_helper->dispatch(pFrame->mpFrame);
          pFrame->mbDispatchDone = true;
        } else {
          MY_LOGW("F(%d) Cam(%d) already dispatch", pFrame->Id(),
                  sp1_helper->getOpenId());
        }
        // earse id from mReqMap/mQtable after doing updateFrame
      }
      vFrame.clear();
    }
  }
  MY_LOGD("DeliverThread stop to run");
}

P1DeliverMgr::~P1DeliverMgr() {
  P1_S_D();
}

};  // namespace NSP1Node
};  // namespace pipeline
};  // namespace v3
};  // namespace NSCam
