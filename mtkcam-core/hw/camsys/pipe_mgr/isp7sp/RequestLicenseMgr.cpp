/*
 * Copyright (C) 2021 MediaTek Inc.
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *      http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */

#define LOG_TAG "MtkCam/RequestLicenseMgr"

#include <internal/mtkcam-core/hw/camsys/pipe_mgr/isp7sp/PipeMgr.h>
#include <internal/mtkcam-core/hw/camsys/pipe_mgr/isp7sp/PipeStream.h>
#include <internal/mtkcam-core/hw/camsys/pipe_mgr/isp7sp/RequestLicense.h>
#include <internal/mtkcam-core/hw/camsys/pipe_mgr/isp7sp/RequestLicenseMgr.h>
#include <internal/mtkcam-core/hw/camsys/pipe_mgr/utils/Log.h>
#include <mtkcam-core/utils/Compiler.h>
#include <mtkcam-interfaces/utils/std/Trace.h>
#include <mtkcam-interfaces/utils/std/TypeTraits.h>
#include <mtkcam-interfaces/utils/sys/FileDescriptor.h>

#include <map>
#include <memory>
#include <mutex>
#include <set>
#include <sstream>
#include <string>
#include <utility>

CAM_ULOG_DECLARE_MODULE_ID(MOD_PIPEMGR_BASIC)

namespace NSCam {
namespace camsys {
namespace pipemgr {
namespace isp7 {

using ::NSCam::utils::sys::FileDescriptor;

RequestLicenseMgr::RequestLicenseMgr(std::shared_ptr<PipeMgr> pipemgr)
    : pipemgr_(pipemgr) {
}

RequestLicenseMgr::~RequestLicenseMgr() {
  infoSet_.clear();
  releasedInfoSet_.clear();

  if (!spareRequestFds_.empty()) {
    std::stringstream debugMsg;
    for (const auto& requestFd : spareRequestFds_)
      debugMsg << " " << requestFd.get();

    spareRequestFds_.clear();
    LOGD("Release spare requestFd(s)(%s )", debugMsg.str().c_str());
  }
}

std::unique_ptr<IRequestLicense> RequestLicenseMgr::acquire() {
  // allocate request
  FileDescriptor requestFd;

  // use a spare request file descriptor if available
  {
    std::lock_guard<std::mutex> _l(spareRequestFdsLock_);
    if (!spareRequestFds_.empty()) {
      requestFd = std::move(spareRequestFds_.front());
      spareRequestFds_.pop_front();
    }
  }

  // otherwise, allocate new one
  if (!requestFd.valid())
    requestFd.reset(pipemgr_->allocateRequest());

  // return failed if allocation failed anyway
  if (!requestFd.valid()) {
    LOGE("acquire RequestLicense failed");
    return nullptr;
  }

  std::lock_guard<std::mutex> _m(infoSetLock_);

  // create and return RequestLicense with allocated request and UserInfo
  auto tmpUserInfo =
    std::make_shared<RequestLicense::UserInfo>(std::move(requestFd));

  auto[_, success] =
    infoSet_.emplace(std::make_pair(tmpUserInfo->getFD(), tmpUserInfo));
  if (UNLIKELY(!success)) {
    LOGW("dump the current UserInfo set:");

    for (const auto& [key, info] : infoSet_)
      LOGW("key(%d) userInfo(%d:%d)", key, info->getFD(), info->getCnt());

    CAM_ULOGM_ASSERT(success, "cannot insert requestFd(%d), please check it",
                     tmpUserInfo->getFD());
  }

  return std::make_unique<RequestLicense>(std::move(tmpUserInfo));
}

std::unique_ptr<IRequestLicense> RequestLicenseMgr::duplicate(
    int32_t availableFd) {
  std::lock_guard<std::mutex> _l(infoSetLock_);

  auto search = infoSet_.find(availableFd);
  if (search != infoSet_.cend())
    return std::make_unique<RequestLicense>(search->second);

  LOGE("invalid request fd(%d)", availableFd);
  return nullptr;
}

void RequestLicenseMgr::release(std::unique_ptr<IRequestLicense>&& reqLicense,
                                bool synchronous, bool verbose) {
  if (!reqLicense) {
    LOGW("invalid RequestLicense, do nothing");
    return;
  }

  std::lock_guard<std::mutex> _l(infoSetLock_);

  // search managed RequestLicense
  const int32_t requestFd = reqLicense->getFD();
  auto search = infoSet_.find(requestFd);
  if (search == infoSet_.cend()) {
    LOGW("attempt to release a non-managed RequestLicense(%d), do nothing",
         requestFd);
    return;
  }

  auto& userInfo(search->second);
  CAM_ULOGM_ASSERT(userInfo, "Get null userInfo, requestFd(%d)", requestFd);

  const bool isNoUser = userInfo->decCnt();

  // notify all blocked calling threads that the
  // last RequestLicense user is going to release the shared RequestLicense.
  if (synchronous && isNoUser) {
    LOGV("LastUser release of FD(%d)", requestFd);
    userInfo->done();
  }

  if (isNoUser) {
    DLOGD("erase requestFd(%d)", requestFd);
    bool needClose = false;

    // NOTE: need to assure that the request is enqueued to driver
    if (userInfo->requestEnqueued()) {
      checkValidOrder(requestFd, userInfo);

      int32_t status = pipemgr_->queueRequest(requestFd);
      CAM_ULOGM_ASSERT(
        LIKELY(status == NSCam::toLiteral(EPipeMgr::NO_ERROR)),
        "queue requestFd(%d) failed, please check it", requestFd);

      if (verbose)
        LOGD("queue requestFd(%d) success", requestFd);
      else
        DLOGD("queue requestFd(%d) success", requestFd);
      if (UNLIKELY(pipemgr_->mTimeTrackingEn))
        userInfo->recordTimePoint();
    } else {
      LOGW("requestFd(%d) was allocated but not enqued yet, close it",
        requestFd);
      needClose = true;
    }

    // move released UserInfo instance to the released table
    {
      std::lock_guard<std::mutex> _m(releasedInfoSetLock_);
      auto[_, success] = releasedInfoSet_.emplace(
          std::make_pair(requestFd, std::move(userInfo)));
      if (UNLIKELY(!success)) {
        LOGW("dump the released UserInfo set size(%zu):",
          releasedInfoSet_.size());

        for (const auto& [key, info] : releasedInfoSet_)
          LOGW("key(%d) userInfo(%d:%d)", key, info->getFD(), info->getCnt());

        CAM_ULOGM_ASSERT(success,
         "cannot insert requestFd(%d), please check it", requestFd);
      }

      infoSet_.erase(requestFd);
    }

    // happens when the user acquire request while not enque buffer
    if (UNLIKELY(needClose))
      pipemgr_->recycle(requestFd, true);
  }

  // block the calling thread if the release flow is synchronous
  if (synchronous) {
    CAM_ULOGM_ASSERT(userInfo, "Get null userInfo, requestFd(%d)", requestFd);
    userInfo->wait();
  }

  // invalidate the calling thread's RequestLicense
  reinterpret_cast<RequestLicense*>(reqLicense.get())->invalidate();

  // reset the calling thread's RequestLicense
  reqLicense->onRequestRelease();
  reqLicense.reset();
}

EPipeMgr RequestLicenseMgr::recycle(int mediaDevId,
                                MtkCameraV4L2API& v4l2API,
                                int32_t requestFd,
                                bool skipReinitRequest) {
  {
    std::lock_guard<std::mutex> _l(releasedInfoSetLock_);

    auto it = releasedInfoSet_.find(requestFd);
    if (UNLIKELY(it == releasedInfoSet_.end())) {
      LOGW("requestFd(%d) does not reside in the releasedInfoSet, do nothing",
       requestFd);
      return EPipeMgr::NO_OPERATION;
    }

    auto &userInfo(it->second);

    if (!userInfo->decEnqueCnt()) {
      LOGD("Still has user not yet to reinit for requestFd(%d)", requestFd);
      return EPipeMgr::NO_ERROR;
    }

    // try to renew the file descriptor
    if (LIKELY(!skipReinitRequest)) {
      if (UNLIKELY(v4l2API.reInitRequest(mediaDevId, requestFd, 10) != 0)) {
        if (errno == EAGAIN) {
          LOGW("requestFd(%d) is still in use by driver, try again", requestFd);
          return EPipeMgr::NO_OPERATION;
        } else {
          LOGE("recycle requestFd(%d) failed(%s)", requestFd, strerror(errno));
          return EPipeMgr::ERROR;
        }
      }

      DLOGD("Reinit for requestFd(%d)", requestFd);
      // put the renewed file descriptor into the spare list
      // and remove it from the released UserInfo set.
      std::lock_guard<std::mutex> _m(spareRequestFdsLock_);
      spareRequestFds_.emplace_back(userInfo->getFD(), userInfo->getFDTag());
    } else {
      // close request file descriptor directly
      LOGD("Directly close FD (%d)", userInfo->getFD());
      FileDescriptor::close(userInfo->getFD(), userInfo->getFDTag());
    }

    userInfo->releaseFD();
    releasedInfoSet_.erase(requestFd);
  }

  DLOGD("%s requestFd(%d) success",
    skipReinitRequest ? "close" : "recycle", requestFd);

  return EPipeMgr::NO_ERROR;
}

void RequestLicenseMgr::raiseRequestEnqueued(int32_t requestFd,
                                             int32_t id) {
  CAM_TRACE_NAME("PipeMgr.RLM.raiseRequestEnqueued");

  std::lock(infoSetLock_, requestFdsToBeQueuedLock_);
  std::lock_guard<std::mutex> _l(infoSetLock_, std::adopt_lock);
  std::lock_guard<std::mutex> _m(requestFdsToBeQueuedLock_, std::adopt_lock);

  auto it = infoSet_.find(requestFd);
  CAM_ULOGM_ASSERT(LIKELY(it != infoSet_.end()),
    "cannot find the RequestLicense of request descriptor(%d)", requestFd);

  // raise requestEnqueued and add the request descriptor to tracking list
  requestFdsToBeQueued_[id].emplace_back(requestFd);
  it->second->raiseRequestEnqueued(id);
  if (UNLIKELY(pipemgr_->mTimeTrackingEn))
    it->second->recordTimePoint();
}

bool RequestLicenseMgr::isInInfoSet(int32_t requestFd) {
  std::lock_guard<std::mutex> _l(infoSetLock_);
  return infoSet_.count(requestFd) == 1;
}

void RequestLicenseMgr::checkValidOrder(
    int32_t requestFd,
    const std::shared_ptr<RequestLicense::UserInfo>& userInfo) {
  CAM_TRACE_NAME("PipeMgr.RLM.checkValidOrder");

  // get all Enqueued-SensorIds along with this file descriptor
  const auto& idList = userInfo->getEnqueIdList();
  if (UNLIKELY(idList.empty()))
    return;  // should never happens

  // Release order should accord with enque order 'with respect to each sensor'
  {
    std::lock_guard<std::mutex> _m(requestFdsToBeQueuedLock_);
    for (const auto id : idList) {
      if (LIKELY(
          (requestFdsToBeQueued_.find(id) != requestFdsToBeQueued_.end()) &&
          (!(requestFdsToBeQueued_[id].empty())) &&
          (requestFdsToBeQueued_[id].front() == requestFd))) {
        requestFdsToBeQueued_[id].pop_front();
      } else {
        auto search = pipemgr_->sensorPipes_.find(pipemgr::isp7::
            SensorId(id & ~SOURCE_MASK));
        if (search != pipemgr_->sensorPipes_.end()) {
          auto pipeStream =
            search->second->getBoundPipeStreamLocked(CHANNEL_ID_IMG0);
          if (LIKELY(pipeStream))
            pipeStream->dumpJobQueue();
        }
        dump(true, true, false);
        auto tb = CAM_ULOG_TIMEBOMB_VERBOSE_CREATE(
          __ULOG_MODULE_ID, "CamDeliver:REVERSE_ORDER", 1, 1, 10000,
          "invalid request file descriptor release order. "
          "REVERSE ORDER occurs when releasing requestFd(%d) "
          "with respect to sensorId(%d)", requestFd, id & ~SOURCE_MASK);
        do {
          ::sleep(10000);
          LOGW("waiting for ulog to commit suicide");
        } while (1);
      }
    }
  }
}

void RequestLicenseMgr::clearTracking(int32_t id) {
  std::lock_guard<std::mutex> _m(requestFdsToBeQueuedLock_);
  requestFdsToBeQueued_.erase(id);
}

void RequestLicenseMgr::dump(
  bool isInfoSetLocked,
  bool isRequestFdsToBeQueuedLocked,
  bool isSpareRequestFdsLocked) const {
  // info set
  if (!isInfoSetLocked)
    dumpInfoSet();
  else
    dumpInfoSetLocked();

  // request fds to be queued
  if (!isRequestFdsToBeQueuedLocked)
    dumpRequestFdsToBeQueued();
  else
    dumpRequestFdsToBeQueuedLocked();

  // spare request fds
  if (!isSpareRequestFdsLocked)
    dumpSpareRequestFds();
  else
    dumpSpareRequestFdsLocked();
}

void RequestLicenseMgr::dumpInfoSet() const {
  std::lock_guard<std::mutex> _l(infoSetLock_);
  dumpInfoSetLocked();
}

void RequestLicenseMgr::dumpInfoSetLocked() const {
  if (!infoSet_.empty()) {
    std::stringstream debugMsg;
    debugMsg << "Orphan request <fd, userCount, sensorId> list: ";
    for (const auto& [fd, userInfo] : infoSet_) {
      const auto idList = userInfo->getEnqueIdList();
      std::string s;
      s = idList.empty()
              ? "- "
              : (idList.front() & SOURCE_MASK) == SOURCE_SENSOR
                  ? "SensorPipe: "
                  : "RawPipe: ";
      for (auto id : idList)
        s = s + std::to_string(id & ~SOURCE_MASK) + " ";
      debugMsg << "( " << fd << ", " << userInfo->getCnt() << ", " << s <<  ")";
    }
    LOGW("%s", debugMsg.str().c_str());
  }
}

void RequestLicenseMgr::dumpRequestFdsToBeQueued() const {
  std::lock_guard<std::mutex> _l(requestFdsToBeQueuedLock_);
  dumpRequestFdsToBeQueuedLocked();
}

void RequestLicenseMgr::dumpRequestFdsToBeQueuedLocked() const {
  if (!requestFdsToBeQueued_.empty()) {
    std::stringstream debugMsg;
    debugMsg << "Request file descriptors to be queued: ( ";
    for (auto[id, fdList] : requestFdsToBeQueued_) {
      debugMsg << "id[" << (id & ~SOURCE_MASK) << "]: ";
      if (fdList.empty())
        debugMsg << "- ";
      for (const auto fd : fdList)
        debugMsg << fd << " ";
    }
    debugMsg << ")";
    LOGW("%s", debugMsg.str().c_str());
  }
}

void RequestLicenseMgr::dumpSpareRequestFds() const {
  std::lock_guard<std::mutex> _l(spareRequestFdsLock_);
  dumpSpareRequestFdsLocked();
}

void RequestLicenseMgr::dumpSpareRequestFdsLocked() const {
  if (!spareRequestFds_.empty()) {
    std::stringstream debugMsg;
    debugMsg << "Spare request file descriptors: (";
    for (const auto& fd : spareRequestFds_)
      debugMsg << " " << fd.get();
    debugMsg << " )";
    LOGW("%s", debugMsg.str().c_str());
  }
}

void RequestLicenseMgr::preAllocateRequests() {
  std::lock_guard<std::mutex> _l(spareRequestFdsLock_);

  if (!spareRequestFds_.empty())
    return;

  // allocate spare request file descriptors for later use
  for (int i = 0; i < kMinimumSpareRequestFds; ++i) {
    int32_t requestFd = pipemgr_->allocateRequest();
    CAM_ULOGM_ASSERT(requestFd != -1, "acquire request file descriptor failed");
    spareRequestFds_.emplace_back(requestFd);
  }
}

}  // namespace isp7
}  // namespace pipemgr
}  // namespace camsys
}  // namespace NSCam
