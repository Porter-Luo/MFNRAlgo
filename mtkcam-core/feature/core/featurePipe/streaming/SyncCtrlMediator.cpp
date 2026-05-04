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
#include "featurePipe/streaming/SyncCtrlMediator.h"
#include "StreamingFeatureNode.h"

#include <memory>
#include <chrono>
#include <utility>
#include "DebugControl.h"
#define PIPE_CLASS_TAG "SyncCtrlMediator"
#define PIPE_TRACE TRACE_SYNC_CTRL_MEDIATOR
#include "featurePipe/core/include/PipeLog.h"
CAM_ULOG_DECLARE_MODULE_ID(MOD_FPIPE_STREAMING);

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {

// ==================== SyncCtrlMap BEGINs here ====================

SyncCtrlMap::SyncCtrlMap() {
}

SyncCtrlMap::~SyncCtrlMap() {
}


SyncCtrlMap::Entry::Entry() {
}

MVOID SyncCtrlMap::initSetting(MBOOL hasRecord) {
  mIsValid = MTRUE;
  mIsEarlySetting = !hasRecord;
  TRACE_FUNC("SyncCtrlMap: valid(%d)/Early(%d)",
                              mIsValid,
                              mIsEarlySetting);
}

MVOID SyncCtrlMap::initNodeMap(const Node_T* node,
                            const Stream_T& stream) {
  TRACE_FUNC_ENTER();
  auto& entry = mNodeEntryMap[node];
  entry.mStream = stream;
  entry.mSyncCtrlData = SyncCtrlData(SyncOrder::NO_SYNC, 0);
  entry.mStatus = mIsEarlySetting ? Entry::Status::READY : Entry::Status::INIT;
  TRACE_FUNC("node(%s) init: size(%zu)s status(%d)",
                              node->getName(),
                              mNodeEntryMap.size(),
                              entry.mStatus);
  TRACE_FUNC_EXIT();
}

MVOID SyncCtrlMap::setSyncCtrlData(const Node_T* src,
                        const Stream_T& stream,
                        const SyncOrder& syncOrder,
                        MUINT32 frameGap) {
  TRACE_FUNC_ENTER();
  if (mIsEarlySetting || !mIsValid) {
    return;
  }
  {
    std::lock_guard<std::mutex> lock(mMutex);
    for (auto& it : mNodeEntryMap) {
      const auto& dstNode = it.first;
      auto& entry = it.second;
      if ((entry.mStream == stream) && entry.canSet()) {
        entry.mSrcNode = src;
        entry.mSyncCtrlData = SyncCtrlData(syncOrder, frameGap);
        entry.mStatus = Entry::Status::READY;
        TRACE_FUNC("stream[%s] src node(%s) set (%d,%d) to dst node(%s)"
                    "status(%d)", stream.c_str(), src->getName(), syncOrder,
                    frameGap, dstNode->getName(), entry.mStatus);
        break;
      }
    }
  }
  mCond.notify_all();
  TRACE_FUNC("Notify from node(%s)", src->getName());
  TRACE_FUNC_EXIT();
}

SyncCtrlData SyncCtrlMap::popSyncCtrlData(const Node_T* node) {
  SyncCtrlData data;
  if (!mIsValid || !isNodeValid(node)) {
    return data;
  }

  auto& entry = mNodeEntryMap[node];
  if (mIsEarlySetting) {
    // no need to wait
    data = std::move(entry.mSyncCtrlData);
  } else {
    std::unique_lock<std::mutex> lock(mMutex);
    TRACE_FUNC("node(%s)(%d) wait +", node->getName(), entry.mStatus);
#if VAL_SYNCCTRL_MEDIATOR_TIMEOUT
    while (!entry.isReady()) {
      if (mCond.wait_for(lock,
              std::chrono::milliseconds(VAL_SYNCCTRL_MEDIATOR_TIMEOUT)) ==
              std::cv_status::timeout) {
        MY_LOGW("Mediator wait sync setting timeout(%d ms): retry",
                VAL_SYNCCTRL_MEDIATOR_TIMEOUT);
      }
    }
#else
    mCond.wait(lock,
                   [&] {return entry.isReady();});
#endif
    data = std::move(entry.mSyncCtrlData);
    TRACE_FUNC("node(%s)(%d) wait -", node->getName(), entry.mStatus);
    entry.mStatus = Entry::Status::USED;
  }
  return data;
}

MBOOL SyncCtrlMap::checkAllDone() const {
  MBOOL ret = MTRUE;
  if (mIsValid) {
    for (auto& it : mNodeEntryMap) {
      const auto& node = it.first;
      const auto& entry = it.second;
      if (!entry.isDone()) {
        MY_LOGW("state(%d)/node(%s) needs to pop out",
                entry.mStatus, node->getName());
        ret = MFALSE;
      }
    }
  }
  return ret;
}

MBOOL SyncCtrlMap::isNodeValid(const Node_T* node) const {
  return mNodeEntryMap.find(node) != mNodeEntryMap.end();
}

// ==================== SyncCtrlMap ENDs here ====================

// ==================== SyncCtrlMediator BEGINs here ====================

SyncCtrlMediator::SyncCtrlMediator() {
}

SyncCtrlMediator::~SyncCtrlMediator() {
}

MBOOL SyncCtrlMediator::init() {
  MBOOL ret = MFALSE;
  if (mState == State::IDLE) {
    ret = MTRUE;
    MY_LOGI("SyncCtrlMediator init");
  }
  return ret;
}

MVOID SyncCtrlMediator::configNodeStreamMap(Node_T* lastNode,
                                            const Stream_T& stream) {
  if (mState == State::IDLE) {
    auto nodeIt = mNodeStreamMap.find(lastNode);
    if (nodeIt == mNodeStreamMap.end()) {
      mNodeStreamMap[lastNode] = stream;
    }
  }
}

MBOOL SyncCtrlMediator::isReady() const {
  return mState == State::READY;
}

MVOID SyncCtrlMediator::applySyncCtrlSetting() {
  stateCheck();
  if (mState == State::READY) {
    std::shared_ptr<ISyncCtrl> syncCtrlRwaitP =
        std::make_shared<SyncCtrlRwaitP>();
    std::shared_ptr<ISyncCtrl> syncCtrlPwaitR =
        std::make_shared<SyncCtrlPwaitR>();
    for (auto& it : mNodeStreamMap) {
      auto& node = it.first;
      const auto& stream = it.second;
      if (stream.isPreview()) {
        node->setSyncCtrlWait(syncCtrlPwaitR);
        node->setSyncCtrlSignal(syncCtrlRwaitP);
      } else if (stream.isRecord()) {
        node->setSyncCtrlWait(syncCtrlRwaitP);
        node->setSyncCtrlSignal(syncCtrlPwaitR);
      }
    }
  }
}

MVOID SyncCtrlMediator::stateCheck() {
  // two different nodes
  if (mNodeStreamMap.size() == 2) {
    mState = State::READY;
  } else {
    mState = State::NONE;
  }
}

MVOID SyncCtrlMediator::genSyncCtrlMap(SyncCtrlMap& syncCtrlMap,
                                                MBOOL hasRecord) {
  syncCtrlMap.initSetting(hasRecord);
  for (const auto& it : mNodeStreamMap) {
    const auto& node = it.first;
    const auto& stream = it.second;
    if (!hasRecord && stream.isRecord()) {
      continue;
    }
    syncCtrlMap.initNodeMap(node, stream);
  }
}

MVOID SyncCtrlMediator::uninit() {
  mState = State::IDLE;
}

void SyncCtrlMediator::print() const {
  PPUtil::AutoLog log(MAKE_PRINTER_I());
  print(log, "SyncCtrlMediator: ");
}

template <typename Log>
void SyncCtrlMediator::print(Log& log, const char* prefix) const {
  if (prefix) log.print("%s", prefix);
  for (const auto& it : mNodeStreamMap) {
    const auto& node = it.first;
    const auto& stream = it.second;
    log.print("Mediator: Node(%s)/stream[%s]: ",
                          node->getName(), stream.c_str());
    log.print("Mediator: State(%d)", mState);
    log.print("\n");
  }
}

// ==================== SyncCtrlMediator ENDs here ====================

}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam
