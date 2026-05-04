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

#ifndef INCLUDE_MTKCAM_CORE_IPC_CBREGISTRY_H_
#define INCLUDE_MTKCAM_CORE_IPC_CBREGISTRY_H_

#include <atomic>
#include <functional>
#include <condition_variable>
#include <list>
#include <mutex>
#include <memory>
#include <unordered_map>

#include "mtkcam-core/ipc/CountingSemaphore.h"
#include "mtkcam-core/ipc/Message.h"

namespace NSCam {
namespace ipc {

class CBRegistry {
 public:
  using CBMap = std::unordered_map<uint32_t, std::function<void(uint8_t)> >;
  using MSG = NSCam::ipc::Message;
  using MSGPtr = std::unique_ptr<MSG>;

  // CBList a helper to record which message id should be
  // callbacked. A callback list has the type list<MSGPtr>
  // since we need to hold the result's lifecycle
  class CBList {
   public:
    explicit CBList(CBRegistry& parent);
    virtual ~CBList();

    // update the callback list
    void update(MSGPtr result);
    // extract one message id from callback list
    bool extract(MSGPtr& result);
    // check if the callback list is empty or not
    bool isEmpty();
    // wait for being notified by ProxyMessageHandler::handleMessage
    bool wait();
    void notify();
    // force exit
    void requestExit();

   private:
    CBRegistry& mParent;

    std::condition_variable mCBListCondition;
    std::mutex mCBListLock;
    std::list<MSGPtr> mList;
    std::unique_ptr<CountingSemaphore> mCountingSemaphore;
    std::atomic<bool> mIsExiting = false;
  };

  explicit CBRegistry(size_t users = 1);
  virtual ~CBRegistry();

  // register callback function into callback map. A callback
  // map has the type <uint32_t, fp> in which uint32_t is the
  // message id and fp is the callback function pointer
  void registerCB(const MSG& req, const std::function<void(uint8_t)>& cb);
  // unregister callback function from callback map
  // and execute the callback function
  void unRegisterCB(MSGPtr result);
  // wait for being notified by ProxyMessageHandler::handleMessage
  void notifyCB();
  bool waitCB();

  // wrapper for callback list
  void updateCBList(MSGPtr result);
  bool extractCBList(MSGPtr& result);
  bool isEmptyCBList();

  // break the loop to exit
  void requestExit();

 private:
  std::mutex mCBRegistryLock;
  CBMap mMap;
  std::unique_ptr<CBList> mCBListPtr;
  // number of users for IPC threads
  const size_t mUsers;
};  // class CBRegistry

}  // namespace ipc
}  // namespace NSCam

#endif  // INCLUDE_MTKCAM_CORE_IPC_CBREGISTRY_H_
