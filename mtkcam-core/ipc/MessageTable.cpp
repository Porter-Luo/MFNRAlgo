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

#define LOG_TAG "MessageTable"

#include "mtkcam-core/ipc/MessageTable.h"

#include <list>
#include <memory>
#include <utility>

#include "mtkcam-core/ipc/utils/Log.h"

namespace NSCam {
namespace ipc {

CAM_ULOG_DECLARE_MODULE_ID(MOD_CAMERA_HAL_SERVER);

MessageTable::MessageTable(size_t users) : mUsers(users) {
  mCountingSemaphore = std::make_unique<CountingSemaphore>(mUsers);
}

void MessageTable::update(MsgPtr mptr) {
  // Currently: Extract message id of message
  uint32_t msgId = mptr->id();
  {
    // insert entry into the table
    std::lock_guard<std::mutex> _l(mMsgTableLock);
    auto search = mMap.find(msgId);
    if (search == mMap.end()) {
      std::list<MsgPtr> tList;
      tList.emplace_back(std::move(mptr));
      mMap.emplace(std::make_pair(msgId, std::move(tList)));
    } else {
      auto& rList = search->second;
      rList.emplace_back(std::move(mptr));
    }
  }
  // signal deque worker thread
  mCountingSemaphore->release();
  SB_LOGD("Release Semaphore of MessageTable");
}

void MessageTable::notify() {
  mMsgTableCondition.notify_all();
}

bool MessageTable::wait() {
  bool ret = true;
  // block to wait for signal
  SB_LOGD("Block to wait for signal");
  mCountingSemaphore->acquire();
  SB_LOGD("Being signaled");

  if (mIsExiting.load(std::memory_order_acquire)) {
    CAM_ULOGMW("MessageTable is exiting");
    ret = false;
  } else {
    SB_LOGD("Extract next entry from MessageTable");
  }

  return ret;
}

bool MessageTable::isEmpty() {
  bool ret = true;
  {
    std::lock_guard<std::mutex> _l(mMsgTableLock);
    ret = mMap.empty();
  }
  return ret;
}

bool MessageTable::extract(std::list<MsgPtr>& rMsgList) {
  std::lock_guard<std::mutex> _l(mMsgTableLock);

  bool ret = false;
  if (!mMap.empty()) {
    auto i = mMap.begin();
    SB_LOGD(
        "extracting entry from message table,"
        "sizeof map=%zu, msgID=%d, sizeof list=%zu",
        mMap.size(), i->first, i->second.size());
    rMsgList = std::move(i->second);
    mMap.erase(i);
    ret = true;
  }

  return ret;
}

void MessageTable::requestExit() {
  // set exiting flag to true
  mIsExiting.store(true, std::memory_order_release);
  // signal all deque worker threads to exit
  mCountingSemaphore->release(mUsers);
  SB_LOGD("Release Semaphore of MessageTable");
}

MessageTable::~MessageTable() {
  // TODO(MTK): consider if abnormal condition happenned
  // any messages left in table should be completed processed
  mMap.clear();
}

}  // namespace ipc
}  // namespace NSCam
