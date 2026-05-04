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

#define LOG_TAG "DefaultReactor"

#include <sys/eventfd.h>
#include <unistd.h>

#include <mtkcam-core/ipc/utils/Log.h>

#include <mtkcam-core/ipc/EventHandler.h>
#include <mtkcam-core/utils/Compiler.h>

#include <mtkcam-core/ipc/DefaultReactor.h>

#include <algorithm>
#include <atomic>
#include <memory>
#include <string>
#include <utility>
#include <vector>

namespace NSCam {
namespace ipc {

CAM_ULOG_DECLARE_MODULE_ID(MOD_IPC_BASIC);

using std::chrono_literals::operator""s;
using ::NSCam::ipc::EventHandler;
using ::NSCam::ipc::EventTypeHelper;
using ::NSCam::ipc::Poller;
using ::NSCam::utils::sys::FileDescriptor;

DefaultReactor::DefaultReactor()
    : mIsExiting(false), mExitEventFd(eventfd(0, EFD_NONBLOCK | EFD_CLOEXEC)) {
  CAM_ULOGM_ASSERT(mExitEventFd.valid(),
                   "create event notification failed (%s)", strerror(errno));
  // Create binary semaphore with resource count to 1
  // lifecycle is hold by DefaultReactor
  mCountingSemaphore = std::make_unique<CountingSemaphore>(1);
}

DefaultReactor::~DefaultReactor() {}

bool DefaultReactor::registerEventHandler(
    const std::weak_ptr<EventHandler> handler) {
  if (auto spt = handler.lock()) {
    bool ret = false;
    {
      std::lock_guard<std::mutex> _l(mHandlersLock);
      auto search = mHandlers.find(spt->fd());
      if (search == mHandlers.end()) {
        mHandlers.emplace(spt->fd(), std::move(handler));
        ret = true;
        SB_LOGD("handler(key: %d) registered", spt->fd());
      } else {
        CAM_ULOGMW("handler(key: %d) already existed", spt->fd());
      }
    }
    mCountingSemaphore->release();
    SB_LOGD("Release Semaphore of Reactor");

    return ret;
  }

  // TODO(MTK): remove expired handler
  CAM_ULOGME("event handler is expired");
  return false;
}

bool DefaultReactor::removeEventHandler(
    const std::weak_ptr<EventHandler> handler) {
  if (auto spt = handler.lock()) {
    return removeEventHandlerByFd(spt->fd());
  }

  // TODO(MTK): remove expired handler
  CAM_ULOGME("event handler is expired");
  return false;
}

void DefaultReactor::loop(const std::chrono::milliseconds& timeout) {
  Poller poller;
  std::vector<std::shared_ptr<EventHandler>> ascendingActiveHandlers;
  std::vector<int> expiredHandlers;
  std::vector<Poller::PollEvent> resultPollEvents;

  SB_LOGD("Block to wait for signal");
  mCountingSemaphore->acquire();
  SB_LOGD("Being signaled");

  while (true) {
    SB_LOGD("(1)");

    // to avoid transient state, clear these containers per round
    poller.clear();
    ascendingActiveHandlers.clear();
    expiredHandlers.clear();
    resultPollEvents.clear();

    {
      // wait for available handlers or exit if requestExit() occurs
      while (true) {
        if (mIsExiting.load(std::memory_order_acquire))
          break;

        {
          std::lock_guard<std::mutex> _l(mHandlersLock);
          if (mHandlers.empty()) {
            CAM_ULOGMW("no available handlers, continue to wait...");
            continue;
          }
        }

        break;
      }

      std::lock_guard<std::mutex> _l(mHandlersLock);

      // assure the lifetime of active handlers
      for (const auto& handler : mHandlers) {
        if (auto spt = handler.second.lock()) {
          SB_LOGD("handler(key: %d) active, add it", handler.first);
          poller.registerPollEvent(handler.first,
                                   EventTypeHelper::toPollEvent(spt->type()));
          ascendingActiveHandlers.push_back(std::move(spt));
        } else {
          CAM_ULOGMW("handler(key: %d) expired, remove it", handler.first);
          expiredHandlers.push_back(std::move(handler.first));
        }
      }

      // sort event handlers by their file descriptor in the ascending order
      std::sort(ascendingActiveHandlers.begin(), ascendingActiveHandlers.end(),
                [](const std::shared_ptr<EventHandler>& a,
                   const std::shared_ptr<EventHandler>& b) {
                  return a->fd() < b->fd();
                });
    }
    // remove expired handlers
    for (const auto& handler : expiredHandlers)
      removeEventHandlerByFd(handler);

    SB_LOGD("mExitEventFd(%d) (2)", mExitEventFd.get());

    // append exit event to the end
    poller.registerPollEvent(mExitEventFd.get(), POLLIN);

    // debugging only
    auto registeredPollEvents = poller.registeredPollEvents();
    SB_LOGD("The registered PollEvent count(%zu) timeout milliseconds(%lld)",
               registeredPollEvents.size(),
               timeout.count());

    // wait for event on file descriptors with timeout if available
    resultPollEvents = poller.poll(timeout);

    SB_LOGD("The result PollEvent count(%zu) (3)", resultPollEvents.size());

    bool exit = false;
    if (!resultPollEvents.empty()) {
      exit = handleExitEvent(resultPollEvents.back());
      resultPollEvents.pop_back();
      handlePollEvent(resultPollEvents, ascendingActiveHandlers);
    } else if (errno == ETIME) {
      CAM_ULOGMW("poll timed out");
    } else {
      CAM_ULOGME("poll failed(%s) errno(%d)", strerror(errno), errno);
    }

    if (exit) {
      SB_LOGD("reactor exits now");
      return;
    }

    SB_LOGD("(4)");
  }
}

void DefaultReactor::requestExit() {
  uint64_t increment = 1;
  ssize_t bytes_sent = 0;
  do {
    bytes_sent = ::write(mExitEventFd.get(), &increment, sizeof(increment));
  } while (bytes_sent == -1 && errno == EINTR);

  SB_LOGD("bytes_sent(%zd)", bytes_sent);

  if (bytes_sent != sizeof(increment)) {
    if (errno != -EAGAIN) {
      CAM_ULOGM_ASSERT(false, "request Reactor to exit failed (%s)",
                       strerror(errno));
    }
    return;
  }

  mIsExiting.store(true, std::memory_order_release);
  // signal Reactor thread to exit
  mCountingSemaphore->release();
  SB_LOGD("Release Semaphore of Reactor");
}

bool DefaultReactor::removeEventHandlerByFd(int handlerFd) {
  std::lock_guard<std::mutex> _l(mHandlersLock);

  auto search = mHandlers.find(handlerFd);
  if (search != mHandlers.end()) {
    mHandlers.erase(search);
    SB_LOGD("handler(key: %d) removed", handlerFd);
    return true;
  } else {
    CAM_ULOGMW("handler(key: %d) does not registered before", handlerFd);
    return false;
  }
}

bool DefaultReactor::handleExitEvent(const Poller::PollEvent& pe) {
  if ((pe.second & POLLIN) != POLLIN)
    return false;

  SB_LOGD("exit event happened");

  uint64_t value = 0;
  ssize_t bytes_received = 0;
  do {
    bytes_received = ::read(mExitEventFd.get(), &value, sizeof(value));
  } while (bytes_received == -1 && errno == EINTR);

  if (bytes_received != sizeof(value)) {
    CAM_ULOGM_ASSERT(false, "handle exit event failed (%s)", strerror(errno));
  }

  return true;
}

void DefaultReactor::handlePollEvent(
    const std::vector<Poller::PollEvent>& pes,
    const std::vector<std::shared_ptr<EventHandler>>& ascendingActiveHandlers) {

  bool isAscendingOrder = std::is_sorted(
      std::begin(ascendingActiveHandlers), std::end(ascendingActiveHandlers),
      [](const std::shared_ptr<EventHandler>& a,
         const std::shared_ptr<EventHandler>& b) { return a->fd() < b->fd(); });

  if (UNLIKELY(!isAscendingOrder)) {
    std::string msg("{ ");
    std::for_each(ascendingActiveHandlers.cbegin(),
                  ascendingActiveHandlers.cend(),
                  [&msg](const std::shared_ptr<EventHandler>& a) {
                    msg = msg + std::to_string(a->fd()) + " ";
                  });
    msg += "}";
    CAM_ULOGM_ASSERT(false,
                     "ascendingActiveHandlers is not in ascending order: %s",
                     msg.c_str());
  }

  for (const auto& pe : pes) {
    // skip poll event with zero revents fields
    if (pe.second == 0) {
      CAM_ULOGMW("fd(%d): skip output event with zero revents fields",
                 pe.first);
      continue;
    }

    // skip abnormal output event
    if (pe.second & (POLLERR | POLLNVAL | POLLHUP)) {
      std::string msg;
      if (EventTypeHelper::hasPollEvent(POLLERR, pe.second))
        msg += "|error condition|";

      if (EventTypeHelper::hasPollEvent(POLLNVAL, pe.second))
        msg += "|invalid file descriptor|";

      if (EventTypeHelper::hasPollEvent(POLLHUP, pe.second))
        msg += "|hand up|";

      CAM_ULOGME("fd(%d): output event failed: %s", pe.first, msg.c_str());
      continue;
    }

    // find event handler and dispatch event to it
    auto binarySearch = [](const std::shared_ptr<EventHandler>* array,
                           std::size_t low, std::size_t high, int key) -> int {
      while (low <= high) {
        std::size_t middle = (low + high) / 2;
        int value = array[middle]->fd();
        if (value < key) {
          low = middle + 1;
        } else if (value > key) {
          high = middle - 1;
        } else {
          return static_cast<int>(middle);
        }
      }
      return -1;  // key not found
    };

    int foundIndex = binarySearch(ascendingActiveHandlers.data(), 0,
                                  ascendingActiveHandlers.size() - 1, pe.first);

    CAM_ULOGM_ASSERT(foundIndex != -1, "cannot find event handler (fd:%d)",
                     pe.first);

    EventHandler& handler(*ascendingActiveHandlers[foundIndex]);
    if (EventTypeHelper::hasEventType(handler.type(), pe.second)) {
      SB_LOGD("dispatch to event handler(fd:%d)", pe.first);
      handler.handleEvent();
    } else {
      CAM_ULOGME("event handler (fd:%d) cannot handle poll events (%hd)",
                 pe.first, pe.second);
    }
  }
}

}  // namespace ipc
}  // namespace NSCam
