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

#define LOG_TAG "Poller"

#include <mtkcam-core/utils/Compiler.h>
#include <mtkcam-core/ipc/utils/Time.h>

#include <mtkcam-core/ipc/utils/Log.h>

#include <mtkcam-core/ipc/Poller.h>

#include <algorithm>
#include <vector>

namespace NSCam {
namespace ipc {

CAM_ULOG_DECLARE_MODULE_ID(MOD_IPC_BASIC);

Poller::Poller() : mPollfds() {}

Poller::Poller(const Poller& rhs) {
  std::shared_lock<std::shared_mutex> _l(rhs.mPollfdsLock);
  mPollfds = rhs.mPollfds;
}

Poller& Poller::operator=(const Poller& rhs) {
  if (this != &rhs) {
    std::unique_lock<std::shared_mutex> _l(mPollfdsLock, std::defer_lock);
    std::shared_lock<std::shared_mutex> _r(rhs.mPollfdsLock, std::defer_lock);
    std::lock(_l, _r);

    mPollfds = rhs.mPollfds;
  }

  return *this;
}
void Poller::registerPollEvent(int fd, int16_t pollEvents) {
  std::lock_guard<std::shared_mutex> _l(mPollfdsLock);

  // check if the file descriptor is registered before
  auto it = findPollfdLocked(fd);

  // modification
  if (it != mPollfds.end()) {
    SB_LOGD("fd(%d) is registered before, overwrites it", it->fd);
    it->fd = fd;
    it->events = pollEvents;
    return;
  }

  // registration
  mPollfds.push_back({fd, pollEvents, 0});
  SB_LOGD("fd(%d) registered", fd);
}

bool Poller::unregisterPollEvent(int fd) {
  std::lock_guard<std::shared_mutex> _l(mPollfdsLock);

  // check if the file descriptor is registered before
  auto it = findPollfdLocked(fd);

  if (it == mPollfds.end()) {
    CAM_ULOGMW("fd(%d) is not registered before, do nothing", fd);
    return false;
  }

  // removal
  dump();
  mPollfds.erase(it);
  SB_LOGD("fd(%d) is unregistered", fd);
  dump();

  return true;
}

std::vector<Poller::PollEvent> Poller::registeredPollEvents() const {
  std::lock_guard<std::shared_mutex> _l(mPollfdsLock);

  // pollfd (fd, events) to PollEvent
  std::vector<Poller::PollEvent> pollfds;
  for (const auto& pd : mPollfds)
    pollfds.push_back({pd.fd, pd.events});

  return pollfds;
}

std::vector<Poller::PollEvent> Poller::poll(std::chrono::milliseconds timeout) {
  // latch and copy the registered file descriptors and pollEvent.
  std::vector<pollfd> pollfds;
  {
    std::lock_guard<std::shared_mutex> _l(mPollfdsLock);
    pollfds = mPollfds;
  }

  if (pollfds.empty()) {
    CAM_ULOGMW("no available registered file descriptor, do nothing");
    return std::vector<Poller::PollEvent>();
  }

  // wait for event on file descriptors with timeout if available
  int retval = 0;
  do {
    timespec timeout_ = utils::durationToTimespec(timeout);

    SB_LOGD("pollfds size(%zu) timeout sec(%ld) nsec(%ld)", pollfds.size(),
               timeout_.tv_sec, timeout_.tv_nsec);

    retval = ::ppoll(pollfds.data(), pollfds.size(),
                     timeout.count() ? &timeout_ : nullptr, nullptr);
  } while (retval == -1 && errno == EINTR);

  // pollfd (fd, revents) to PollEvent
  std::vector<Poller::PollEvent> resultPollfds;

  if (retval > 0) {
    for (const auto& pd : pollfds)
      resultPollfds.push_back({pd.fd, pd.revents});
  } else if (retval == 0) {
    // the errno is undefined when the return value of ppoll() is zero,
    // so we set it to indicate the timed out status.
    // reference: https://linux.die.net/man/2/ppoll
    errno = ETIME;
    SB_LOGD(
        "ppoll() timed out and no file descriptors were ready(%s) errno(%d)",
        strerror(errno), errno);
  } else {
    CAM_ULOGME("ppoll() failed(%s) errno(%d)", strerror(errno), errno);
  }

  return resultPollfds;
}

void Poller::clear() {
  std::lock_guard<std::shared_mutex> _l(mPollfdsLock);
  mPollfds.clear();
}

std::vector<pollfd>::iterator Poller::findPollfdLocked(int fd) {
  // check if the file descriptor is registered before
  return std::find_if(mPollfds.begin(), mPollfds.end(),
                      [fd](const pollfd& value) { return value.fd == fd; });
}

void Poller::dump() const {
  if (mPollfds.empty()) {
    CAM_ULOGMW("mPollfds is empty");
  } else {
    // dump pollfds
    for (const auto& pd : mPollfds)
      SB_LOGD("fd(%d) events(%hu) revents(%hu)", pd.fd, pd.events,
                 pd.revents);
  }
}

}  // namespace ipc
}  // namespace NSCam
