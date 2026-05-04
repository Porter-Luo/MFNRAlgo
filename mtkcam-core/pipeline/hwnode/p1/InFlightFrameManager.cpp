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

#include "./include/InFlightFrameManager.h"

#include <memory>
#include <utility>
#include <unordered_map>

#include "./include/Frame.h"
#include "./include/P1NodeImp.h"

namespace NSCam {
namespace v3 {
namespace pipeline {
namespace NSP1Node {

// prefix
ACTION& operator++(ACTION& a) {
  assert(a != ACTION_END);
  a = static_cast<ACTION>(a + 1);
  return a;
}
// posfix
ACTION operator++(ACTION& a, int) {
  assert(a != ACTION_END);
  ++a;
  return static_cast<ACTION>(a - 1);
}
// prefix
ACTION& operator--(ACTION& a) {
  assert(a != ACTION_BEGIN);
  a = static_cast<ACTION>(a - 1);
  return a;
}
// posfix
ACTION operator--(ACTION& a, int) {
  assert(a != ACTION_BEGION);
  --a;
  return static_cast<ACTION>(a + 1);
}
InFlightFrameManager::InFlightFrameManager(
    const std::shared_ptr<P1NodeImp>& p1, MINT32 loglevel)
    : bIsDrained(MFALSE),
      mLogLevel(loglevel),
      mClassName(__FUNCTION__),
      mwp1_helper(p1) {
  mQtable.resize(ACTION::ACTION_END);
}

InFlightFrameManager::~InFlightFrameManager() {
  mQtable.clear();
}

int32_t InFlightFrameManager::registerFrame(std::shared_ptr<Frame>&& frame) {
  std::lock_guard<std::mutex> l(mQueLock);
  if (unlikely(frame == nullptr)) {
    MY_LOGE("frame is nullptr");
    return -EINVAL;
  }
  auto id = frame->Id();
  if (frame->getStatus() != Frame::STATUS::PREQ) {
    mQtable[ENQUE].emplace(id, std::move(frame));
    mReqQue.emplace_back(id, ACTION::ENQUE);
  } else {
    mQtable[QUEUE].emplace(id, std::move(frame));
    mReqQue.emplace_back(id, ACTION::QUEUE);
  }
  // for dispatch in-order
  mReqInOrder.emplace_back(id);
  return 0;
}

std::shared_ptr<Frame> InFlightFrameManager::findFrame(MUINT32 id) {
  std::lock_guard<std::mutex> l(mQueLock);
  auto it = std::find_if(mReqQue.begin(), mReqQue.end(),
                         [&id](const std::pair<MUINT32, ACTION>& element) {
                           return element.first == id;
                         });
  if (unlikely(it == mReqQue.end())) {
    MY_LOGE("cannot find request id(%d) in reqQue", id);
    return nullptr;
  }
  auto cur_action = it->second;
  auto table_it = mQtable[cur_action].find(id);
  if (unlikely(table_it == mQtable[cur_action].end())) {
    MY_LOGE("cannot find request id(%d) in action(%d) table", id, cur_action);
    return nullptr;
  }
  return table_it->second;
}

std::shared_ptr<Frame> InFlightFrameManager::getFrame(ACTION act) {
  std::lock_guard<std::mutex> l(mQueLock);
  if (!mQtable[act].empty()) {
    return mQtable[act].begin()->second;
  } else {
    MY_LOGW("cannot get request in action(%d)", act);
    return nullptr;
  }
}

int32_t InFlightFrameManager::updateFrame(MUINT32 id) {
  std::unique_lock<std::mutex> l(mQueLock);
  auto it = std::find_if(mReqQue.begin(), mReqQue.end(),
      [&id](const std::pair<MUINT32, ACTION>& element) {
        return element.first == id;
      });
  if (it == mReqQue.end()) {
    MY_LOGE("cannot find request id(%d) in reqQue", id);
    return -EINVAL;
  }

  auto cur_action = it->second;
  auto table_it = mQtable[cur_action].find(id);
  if (unlikely(table_it == mQtable[cur_action].end())) {
    MY_LOGE("cannot find request id(%d) in action(%d) table", id, cur_action);
    return -EINVAL;
  }
  const auto& frame = table_it->second;
  auto openId = frame->mConfig->mOpenId;
  auto traceDbg = frame->mbTraceDebug;

  switch (frame->getStatus()) {
    case Frame::STATUS::DROP:
      {
        constexpr auto next_action = ACTION::FLUSH;
        mQtable[next_action].emplace(table_it->first, std::move(frame));
        mQtable[cur_action].erase(table_it);
        it->second = next_action;
      }
      l.unlock();
      mCv.notify_all();
      break;
    case Frame::STATUS::DONE:
      {
        constexpr auto next_action = ACTION::DEL;
        mQtable[next_action].emplace(table_it->first, std::move(frame));
        mQtable[cur_action].erase(table_it);
        it->second = next_action;
      }
      l.unlock();
      mCv.notify_all();
      break;
    case Frame::STATUS::END:
      while (!mCv_fs.wait_for(l, std::chrono::milliseconds(5000),
            [&] { return frame->mbIsNddDone; })) {
        MY_LOGW("Cam::%d, Wait for id (%d) ndd done++", openId, id); }
      mQtable[cur_action].erase(table_it);
      mReqQue.erase(it);
      FUNCTION_TRACE_F_ASYNC_END(traceDbg, "Cam::%d@P1-request|%d|%d",
                                openId, id, id);
      P1_DETAIL_LOGD(mLogLevel, "id(%d) erase!!!", id);
      if (!mQtable[ACTION::FLUSH].empty() || mReqQue.empty()) {
        l.unlock();
        mCv.notify_all();
      }
      break;
    case Frame::STATUS::PREQ:
      {
        if (frame->mbEarlyDispatch) {
          constexpr auto next_action = ACTION::DEL;
          mQtable[next_action].emplace(table_it->first, std::move(frame));
          mQtable[cur_action].erase(table_it);
          it->second = next_action;
        } else {
          constexpr auto next_action = ACTION::DEQUE;
          mQtable[next_action].emplace(table_it->first, std::move(frame));
          mQtable[cur_action].erase(table_it);
          it->second = next_action;
        }
      }
      break;
    case Frame::STATUS::OK:
    case Frame::STATUS::INIT:
      {
        constexpr auto next_action = ACTION::DEQUE;
        mQtable[next_action].emplace(table_it->first, std::move(frame));
        mQtable[cur_action].erase(table_it);
        it->second = next_action;
      }
      break;
    case Frame::STATUS::READY:
      {
        constexpr auto next_action = ACTION::READY;
        mQtable[next_action].emplace(table_it->first, std::move(frame));
        mQtable[cur_action].erase(table_it);
        it->second = next_action;
      }
      break;
    case Frame::STATUS::ENQ:
      {
        constexpr auto next_action = ACTION::ENQUE;
        mQtable[next_action].emplace(table_it->first, std::move(frame));
        mQtable[cur_action].erase(table_it);
        it->second = next_action;
      }
      break;
    case Frame::STATUS::DEQ:
      {
        constexpr auto next_action = ACTION::DEQUE;
        mQtable[next_action].emplace(table_it->first, std::move(frame));
        mQtable[cur_action].erase(table_it);
        it->second = next_action;
      }
      break;
    default:
      MY_LOGE("Frame STATUS:%d is not handled, cur_action:%d",
          frame->getStatus(), cur_action);
      std::abort();
  }
  P1_DETAIL_LOGD(mLogLevel, "openId(%d) id(%d) action(%d)", openId,
                  id, cur_action);
  return 0;
}

void InFlightFrameManager::dispatchTriggerWaiting() {
  std::unique_lock<std::mutex> l(mQueLock);
  mCv.wait(l, [this] {
    for (auto const& [id, frm] : mQtable[ACTION::FLUSH]) {
      if (checkFlushDispatchable(id, frm)) {
        return true;
      }
    }
    for (auto const& [id, frm] : mQtable[ACTION::DEL]) {
      if (frm->mIsReprocessed) {
        MY_LOGD("ZSL frame(%d) need dispatch first", id);
        return true;
      }
    }
    bool ret = false;
    if (!mQtable[ACTION::DEL].empty() && !mReqInOrder.empty()) {
      for (auto const& [id, category] : mReqQue) {
        if (category == ACTION::DEL) {
          ret = (id == *mReqInOrder.begin());
          break;
        }
      }
    }
    return ret || bIsDrained;
  });
}

void InFlightFrameManager::start() {
  {
    std::lock_guard<std::mutex> l(mQueLock);
    bIsDrained = MFALSE;
  }
  mCv.notify_all();
}

// Maybe no-need
/*
int32_t InFlightFrameManager::flushFrame() {
  std::lock_guard<std::mutex> l(mQueLock);
  for (auto item : mQtable[ACTION::QUEUE]) {
    auto frame = item.second;
    frame->performAction(Frame::STATUS::DROP, false);
  }
  for (auto item : mQtable[ACTION::ENQUE]) {
    auto frame = item.second;
    frame->performAction(Frame::STATUS::DROP, false);
  }
  return 0;
}
*/

int32_t InFlightFrameManager::waitUntilDrain() {
  bool ret;
  {
    std::unique_lock<std::mutex> l(mQueLock);

    P1_DETAIL_LOGD(mLogLevel, "Wait request done +");
    ret = mCv.wait_for(l, std::chrono::milliseconds(100) /*timeout*/,
        [this] { return mReqQue.empty(); });
    for (auto item : mReqQue) {
      P1_BASIC_LOGD(mLogLevel, "id(%d) action(%d)", item.first, item.second);
    }
    bIsDrained = ret;
  }
  mCv.notify_all();
  P1_DETAIL_LOGD(mLogLevel, "Wait request done -");
  /*
      for (auto item : mQtable[ACTION::ENQUE]) {
          auto frame = item.second;
          frame->updateState(Frame::STATUS::DROP);
          frame->performAction();
      }
  */
  return (ret) ? 0 : -EINVAL;
}

MVOID
InFlightFrameManager::dump(bool bForceDump) {
  if (mLogLevel >= DETAIL_LOG_LEVEL || bForceDump) {
    std::lock_guard<std::mutex> l(mQueLock);
    P1_DETAIL_LOGD(mLogLevel, "Inflight queue size : %zu", mQtable.size());
    for (ACTION i = QUEUE; i < ACTION_END; i++) {
      auto const& inflight_map = mQtable[i];
      for (auto it = inflight_map.begin(); it != inflight_map.end(); ++it) {
        P1_DETAIL_LOGD(mLogLevel, "ACTION(%d), Id(%d), ref_cnt(%zu)",
                       static_cast<MINT32>(i), it->first,
                       it->second.use_count());
      }
    }
  }
}

bool InFlightFrameManager::checkFlushDispatchable(
    MUINT32 id, const std::shared_ptr<Frame>& frm) {
  auto sp1_helper = mwp1_helper.lock();
  if (unlikely(sp1_helper == nullptr)) {
    MY_LOGE("P1node lock fail");
    return false;
  }
  // For low-mem case, we should drop frame after the previous frames
  // are dispatched, but in low framerate is unnecessary.
  // Since drop frame need to acquire buffer to mark error status
  return (frm->mIsStreamAcquired || mReqQue.front().first == id ||
    sp1_helper->mStoreState.load(std::memory_order_acquire)
      != STORE_STATE::DISABLE);
}

void InFlightFrameManager::notify(eModule module, NddData& data, void* buffer) {
  std::shared_ptr<Frame> spFrame = findFrame(data.frameNo);
  if (spFrame == nullptr) {
    MY_LOGE("spFrame == nullptr");
    return;
  }
  if (spFrame->mNddStreamNum != 1) {
    spFrame->mNddStreamNum--;
    return;
  }
  auto sp1_helper = mwp1_helper.lock();
  for (size_t i = 0; i < spFrame->mvSubFrm.size(); i++) {
    auto& sub = spFrame->mvSubFrm[i];
    auto info = sub->getFrameInfo();
    info->releaseNddStreamInfo();
    IStreamBufferSet& rStreamBufferSet =
        spFrame->mpFrame->getStreamBufferSet();
    {
#if MTKCAM_HW_NODE_LOG_LEVEL_DEFAULT > 2
      auto tb = CAM_ULOG_TIMEBOMB_VERBOSE_CREATE(
              Utils::ULog::MOD_P1NODE_BASIC,
              "Pipeline::applyRelease",
              1500, 3000, 3000,
              "Pipeline::applyRelease takes too long");
#endif
      rStreamBufferSet.applyRelease(sp1_helper->getNodeId());
    }
  }
  spFrame->mbIsNddDone = true;
  mCv_fs.notify_all();
}

};  // namespace NSP1Node
};  // namespace pipeline
};  // namespace v3
};  // namespace NSCam
