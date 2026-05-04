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

#define LOG_TAG "CBRegistry"

#include "mtkcam-core/ipc/CBRegistry.h"

#include <memory>
#include <utility>

#include "mtkcam-core/ipc/utils/Log.h"

namespace NSCam {
namespace ipc {

CAM_ULOG_DECLARE_MODULE_ID(MOD_CAMERA_HAL_SERVER);

CBRegistry::CBRegistry(size_t users) : mUsers(users) {
  mCBListPtr = std::make_unique<CBList>(*this);
}

CBRegistry::~CBRegistry() {
  mMap.clear();
}

void CBRegistry::registerCB(const MSG& req,
                            const std::function<void(uint8_t)>& cb) {
  uint32_t id = req.id();
  {
    std::lock_guard<std::mutex> _l(mCBRegistryLock);
    auto search = mMap.find(id);
    if (search != mMap.end()) {
      CAM_ULOGME("CB has registered, ERROR with msgID=%u", id);
      return;
    } else {
      mMap.emplace(std::make_pair(id, cb));
    }
  }
}

void CBRegistry::unRegisterCB(MSGPtr result) {
  std::function<void(uint8_t)> cb;
  const uint8_t& status = *(result->payload().data.data());
  {
    std::lock_guard<std::mutex> _l(mCBRegistryLock);
    auto search = mMap.find(result->id());
    if (search != mMap.end()) {
      SB_LOGD("CB unRegistered, msgID=%u, msgPtr:%p, status:%d",
                 result->id(), static_cast<void*>(result.get()), status);
      cb = search->second;
      mMap.erase(search);
    } else {
      CAM_ULOGME("CB has not registered, ERROR with msgID=%u", result->id());
      return;
    }
  }
  // process the callback function
  cb(status);
  // result's lifecycle ends here after processsCB()
}

void CBRegistry::updateCBList(MSGPtr result) {
  // update callback list
  mCBListPtr->update(std::move(result));
}

bool CBRegistry::extractCBList(MSGPtr& result) {
  bool ret = mCBListPtr->extract(result);
  return ret;
}

bool CBRegistry::isEmptyCBList() {
  bool ret = mCBListPtr->isEmpty();
  return ret;
}

void CBRegistry::requestExit() {
  mCBListPtr->requestExit();
}

void CBRegistry::notifyCB() {
  mCBListPtr->notify();
}

bool CBRegistry::waitCB() {
  bool ret = true;
  ret = mCBListPtr->wait();
  return ret;
}

CBRegistry::CBList::CBList(CBRegistry& parent) : mParent(parent) {
  mCountingSemaphore = std::make_unique<CountingSemaphore>(mParent.mUsers);
}

CBRegistry::CBList::~CBList() {
  mList.clear();
}

void CBRegistry::CBList::update(MSGPtr result) {
  {
    std::lock_guard<std::mutex> _l(mCBListLock);
    mList.emplace_back(std::move(result));
  }
  // signal deque worker thread
  mCountingSemaphore->release();
  SB_LOGD("Release Semaphore of CBList");
}

bool CBRegistry::CBList::extract(MSGPtr& result) {
  bool ret = false;
  {
    std::lock_guard<std::mutex> _l(mCBListLock);
    if (!mList.empty()) {
      result = std::move(mList.front());
      mList.pop_front();
      ret = true;
    }
  }
  return ret;
}

bool CBRegistry::CBList::isEmpty() {
  bool ret = true;
  {
    std::lock_guard<std::mutex> _l(mCBListLock);
    ret = mList.empty();
  }
  return ret;
}

bool CBRegistry::CBList::wait() {
  bool ret = true;
  // block to wait for signal
  SB_LOGD("Block to wait for signal");
  mCountingSemaphore->acquire();
  SB_LOGD("Being signaled");

  if (mIsExiting.load(std::memory_order_acquire)) {
    CAM_ULOGMW("CBRegistry is exiting");
    ret = false;
  } else {
    SB_LOGD("Extract next entry from CBList");
  }

  return ret;
}

void CBRegistry::CBList::notify() {
  mCBListCondition.notify_all();
}

void CBRegistry::CBList::requestExit() {
  // set exiting flag to true
  mIsExiting.store(true, std::memory_order_release);
  // signal all deque worker threads to exit
  mCountingSemaphore->release(mParent.mUsers);
  SB_LOGD("Release Semaphore of CBList");
}

}  // namespace ipc
}  // namespace NSCam
