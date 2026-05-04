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

#include <memory>
#include <utility>

#include "mtkcam-interfaces/utils/proc/Gate.h"


namespace NSCam {
namespace Proc {

inline DefaultArbitrator::AutoQueueing::AutoQueueing(
    DefaultArbitrator* self, const std::shared_ptr<ArbitRef>& arbitRef)
    : mSelf(self), mArbitRef(arbitRef) {
  mSelf->evaluate(mArbitRef);
  auto iter = std::find_if(
      mSelf->mWaitingQueue.begin(), mSelf->mWaitingQueue.end(),
      [this](const std::shared_ptr<ArbitRef>& iRef) -> bool {
        return mSelf->priorTo(mArbitRef, iRef);  // arbitRef < iRef
      });
  mSelf->mWaitingQueue.insert(iter, mArbitRef);
}

inline DefaultArbitrator::AutoQueueing::~AutoQueueing() {
  if (mArbitRef.get() == mSelf->mWaitingQueue.front().get()) {
    mSelf->mWaitingQueue.pop_front();
    if (!mSelf->mFreePasses.empty())
      mSelf->mQueueing.notify_all();
  } else {
    auto iter = std::find_if(
        mSelf->mWaitingQueue.begin() + 1, mSelf->mWaitingQueue.end(),
        [this](const std::shared_ptr<ArbitRef>& iRef) -> bool {
          return mArbitRef.get() == iRef.get();
        });
    mSelf->mWaitingQueue.erase(iter);
  }
}


DefaultArbitrator::DefaultArbitrator(int numOfPasses, InstanceId instanceId)
    : mInstanceId(instanceId), mNumOfPasses(numOfPasses) {
  for (int i = 0; i < numOfPasses; i++) {
    mFreePasses.push_back(
        std::make_shared<Pass>(mInstanceId, 0x8000 + i));
  }
}

DefaultArbitrator::~DefaultArbitrator() {
  std::lock_guard<std::mutex> lock(mMutex);
  _PROC_INT_ASSERT(mWaitingQueue.empty());
  _PROC_INT_ASSERT(mFreePasses.size() == static_cast<size_t>(mNumOfPasses));
  for (auto& pass : mFreePasses)
    pass->invalidate();
}

std::shared_ptr<Pass> DefaultArbitrator::acquire(
    const std::shared_ptr<ArbitRef>& arbitRef, int timeoutMs) {
  std::unique_lock<std::mutex> lock(mMutex);
  bool take = false;

  if (arbitRef->isAbandoned()) {
    take = false;
  } else if (!mFreePasses.empty()) {
    take = true;
  } else if (timeoutMs == 0) {
    take = false;
  } else {
    auto beginTime = std::chrono::steady_clock::now();
    auto timeoutDuration = std::chrono::milliseconds(timeoutMs);
    AutoQueueing autoQueue(this, arbitRef);

    while (mFreePasses.empty() ||
           mWaitingQueue.front().get() != arbitRef.get()) {
      // To optimize, we may give every ArbitRef a condition_variable
      if (timeoutMs > 0)
        mQueueing.wait_for(lock, timeoutDuration);
      else
        mQueueing.wait(lock);

      if (arbitRef->isAbandoned()) {
        return std::shared_ptr<Pass>();
      }

      if (timeoutMs > 0 && mFreePasses.empty()) {
        auto elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(
            std::chrono::steady_clock::now() - beginTime);
        if (elapsed >= timeoutDuration)
          return std::shared_ptr<Pass>();
        timeoutDuration = timeoutDuration - elapsed;
      }
    }

    take = true;
  }

  if (take) {
    auto pass = std::move(mFreePasses.front());
    mFreePasses.pop_front();
    pass->grant(arbitRef->requester, arbitRef->inputRequestId);
#ifdef ARBITRATOR_STRICT_PASS_CHECK
    mIssued.emplace_back(pass);
#endif
    this->onAcquired(pass);
    return std::move(pass);
  }

  return std::shared_ptr<Pass>();
}

void DefaultArbitrator::release(InstanceId, std::shared_ptr<Pass>&& pass) {
  _PROC_INT_ASSERT(pass->getArbitratorId() == getInstanceId());
  std::lock_guard<std::mutex> lock(mMutex);

  this->onReleased(pass);

#ifdef ARBITRATOR_STRICT_PASS_CHECK
  auto iter = std::find_if(mIssued.begin(), mIssued.end(),
      [&pass](const std::weak_ptr<Pass>& issued) {
        auto passWeak = issued.lock();
        return (pass == passWeak);
      });
  _PROC_INT_ASSERT(iter != mIssued.end());
  mIssued.erase(iter);
#endif

  pass->recycle();
  mFreePasses.emplace_back(std::move(pass));
  if (!mWaitingQueue.empty())
    mQueueing.notify_all();
}

void DefaultArbitrator::abandon(
    const std::shared_ptr<ArbitRef>& arbitRef) {
  std::lock_guard<std::mutex> lock(mMutex);
  arbitRef->setAbandon(true, ArbitRef::IAmArbitrator());
  if (!mWaitingQueue.empty())
    mQueueing.notify_all();
}

void DefaultArbitrator::evaluate(const std::shared_ptr<ArbitRef>& arbitRef) {
  arbitRef->setPriority(static_cast<int>(arbitRef->requester));
}

bool DefaultArbitrator::priorTo(
    const std::shared_ptr<ArbitRef>& a, const std::shared_ptr<ArbitRef>& b) {
  RequestId idOfA = a->inputRequestId, idOfB = b->inputRequestId;
  if (idOfA < idOfB)
    return true;
  else if (idOfA > idOfB)
    return false;
  return (a->getPriority() < b->getPriority());
}

}  // namespace Proc
}  // namespace NSCam

