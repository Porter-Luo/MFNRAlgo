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

#ifndef INCLUDE_MTKCAM_CORE_IPC_DEFAULTREACTOR_H_
#define INCLUDE_MTKCAM_CORE_IPC_DEFAULTREACTOR_H_

#include <mtkcam-core/ipc/CountingSemaphore.h>
#include <mtkcam-core/ipc/EventType.h>
#include <mtkcam-core/ipc/Poller.h>
#include <mtkcam-core/ipc/Reactor.h>
#include <mtkcam-core/ipc/utils/Time.h>
#include <mtkcam-interfaces/utils/sys/FileDescriptor.h>

#include <condition_variable>
#include <map>
#include <memory>
#include <mutex>
#include <vector>

namespace NSCam {
namespace ipc {

class EventHandler;

// A poll-based Reactor implementation.
class DefaultReactor final : public Reactor {
 public:
  DefaultReactor();
  ~DefaultReactor();

  bool registerEventHandler(std::weak_ptr<EventHandler> handler) override;
  bool removeEventHandler(std::weak_ptr<EventHandler> handler) override;

  void loop(const std::chrono::milliseconds& timeout) override;

  void requestExit() override;

 private:
  mutable std::mutex mHandlersLock;
  std::condition_variable mHandlersCondition;
  std::unique_ptr<CountingSemaphore> mCountingSemaphore;

  // key: file descriptor, value: registered EventHandler
  std::map<int, std::weak_ptr<EventHandler>> mHandlers;
  std::atomic_bool mIsExiting;

  ::NSCam::utils::sys::FileDescriptor mExitEventFd;

  bool removeEventHandlerByFd(int handlerFd);

  bool handleExitEvent(const Poller::PollEvent& pe);
  void handlePollEvent(const std::vector<Poller::PollEvent>& pes,
                       const std::vector<std::shared_ptr<EventHandler>>&
                           ascendingActiveHandlers);
};  // DefaultReactor

}  // namespace ipc
}  // namespace NSCam

#endif  // INCLUDE_MTKCAM_CORE_IPC_DEFAULTREACTOR_H_
