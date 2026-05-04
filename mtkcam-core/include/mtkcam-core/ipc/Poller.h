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

#ifndef INCLUDE_MTKCAM_CORE_IPC_POLLER_H_
#define INCLUDE_MTKCAM_CORE_IPC_POLLER_H_

#include <poll.h>

#include <chrono>
#include <mutex>
#include <shared_mutex>
#include <utility>
#include <vector>

namespace NSCam {
namespace ipc {

using std::chrono_literals::operator""s;

// Poller waits for some event specified by the registered file descriptors.
class Poller final {
 public:
  Poller();
  // copy ctor
  Poller(const Poller& rhs);
  // copy assignment operator
  Poller& operator=(const Poller& rhs);

  // Register a file descriptor to the Poller instance.
  // The poll() call then waits for some event on the file descriptor.
  // A registration of the same file descriptor overwrites the pollEvent.
  // The order of the registered file descriptor is kept by the Poller instance.
  // @param fd A file descriptor that is to be registered with the Poller
  // instance.
  // @param pollEvent A bit mask specifying the events of interest.
  void registerPollEvent(int fd, int16_t pollEvents);

  // Unregister a file descriptor tracking by the Poller instance.
  // @param fd A file descriptor that is to be unregistered from the Poller
  // instance.
  // @return Returns ture for a successful file descriptor removal.
  // Otherwise return false if the file descriptor does not registered before.
  bool unregisterPollEvent(int fd);

  // A pair of pollable file descriptor and its requested or returned events.
  // The latter one depends on the context of its usage.
  using PollEvent = std::pair<int, int16_t>;

  // Get the list of registered file descriptors and PollEvent thereof.
  // @param Return the registered PollEvent list.
  std::vector<PollEvent> registeredPollEvents() const;

  // Waits for some event specified by the registered file descriptors.
  // @param timeout Specify the number of milliseconds that the poll() call
  // should be blocked and waits for at least one of the events occurs
  // on the registered file descriptors.
  // The default timeout is indefinite which means the poll() call will be
  // blocked until there is at least an available event on one of
  // the registered file descriptors at least.
  // @return Returns the result of registered PollEvent list.
  // Otherwise an empty list is returned and errno is set.
  std::vector<PollEvent> poll(std::chrono::milliseconds timeout = 0s);

  // Erase all registered file descriptors and their events from
  // the Poller instance.
  void clear();

 private:
  mutable std::shared_mutex mPollfdsLock;
  std::vector<pollfd> mPollfds;

  inline std::vector<pollfd>::iterator findPollfdLocked(int fd);

  // debugging only
  void dump() const;
};  // class Poller

}  // namespace ipc
}  // namespace NSCam

#endif  // INCLUDE_MTKCAM_CORE_IPC_POLLER_H_
