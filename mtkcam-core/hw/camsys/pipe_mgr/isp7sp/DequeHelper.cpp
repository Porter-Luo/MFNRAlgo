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

#define LOG_TAG "MtkCam/DequeHelper"

#include <sys/syscall.h>
#include <sys/resource.h>

#include <internal/mtkcam-core/hw/camsys/pipe_mgr/isp7sp/DequeHelper.h>
#include <internal/mtkcam-core/hw/camsys/pipe_mgr/utils/Log.h>
#include <internal/mtkcam-core/hw/camsys/pipe_mgr/isp7sp/PipeMgr.h>
#include <internal/mtkcam-core/hw/camsys/pipe_mgr/isp7sp/RequestLicenseMgr.h>
#include <internal/mtkcam-core/hw/camsys/pipe_mgr/isp7sp/StringProvider.h>
#include <mtkcam-interfaces/utils/std/Trace.h>
#include <mtkcam-interfaces/perfCtrl/ICam3PerfCtrl.h>
#include <mtkcam-interfaces/def/PriorityDefs.h>

#include <array>
#include <csignal>
#include <memory>
#include <string>
#include <tuple>
#include <utility>
#include <vector>
#include <unordered_map>

CAM_ULOG_DECLARE_MODULE_ID(MOD_PIPEMGR_BASIC)

namespace NSCam {
namespace camsys {
namespace pipemgr {
namespace isp7 {

void DequeHelper::appendDequeListener(
    std::unique_ptr<DequeListener>&& listener) {
  if (dequeListenerList_.front() && listener &&
      dequeListenerList_.front()->getId() == listener->getId()) {
    LOGD("sensorId(%u) dequeListener is exist", listener->getId());
  } else {
    dequeListenerList_.push_back(std::move(listener));
  }
  CAM_ULOGM_ASSERT(dequeListenerList_.size() == 1, "unexpected size of "
    "dequeListenerList_(%zu) != 1 ", dequeListenerList_.size());
}

void DequeHelper::removeDequeListener() {
  if (dequeListenerList_.empty())
    return;
  dequeListenerList_.pop_front();
}

void DequeHelper::startDequeLoop() {
  CAM_TRACE_CALL();
  dequeLooping_.store(true, std::memory_order_release);
  if (!dequeThread_.joinable()) {
    LOGD("sensorId(%u) start deque loop", mId);
    dequeThread_ = std::thread([this]() { dequeLoop(); });
  } else {
    LOGD("sensorId(%u) resume deque loop", mId);
    dequeSuspend_.store(false, std::memory_order_release);
    std::lock_guard _l(dequeSuspendLock_);
    dequeSuspendCv_.notify_one();
  }
}

void DequeHelper::stopDequeLoop(bool exit) {
  CAM_TRACE_CALL();
  if (dequeThread_.joinable()) {
    if (exit) {
      dequeLooping_.store(false, std::memory_order_release);
      dequeSuspend_.store(false, std::memory_order_release);
      LOGD("sensorId(%u) stop deque loop", mId);
      std::lock_guard _l(dequeSuspendLock_);
      dequeSuspendCv_.notify_one();
    } else {
      dequeSuspend_.store(true, std::memory_order_release);
      dequeLooping_.store(false, std::memory_order_release);
      LOGD("sensorId(%u) suspend deque loop", mId);
    }
  }
}

void DequeHelper::exitDequeLoop() {
  if (dequeThread_.joinable()) {
    LOGD("sensorId(%u) join deque loop", mId);
    dequeThread_.join();
  }
  isRunning = false;
}

void DequeHelper::dequeLoop() {
  std::unique_ptr<PerfOperator> idlePerf;  // Idle preference lifted once
                                           // this pointer is released.
  applyThreadSettings(idlePerf);

  auto mainPipeStream = getMainPipeStream();
  auto deqListener = getFrontDequeListener();

  // pre check
  CAM_ULOGM_ASSERT(
    mType == UserType::SENSOR_PIPE || mType == UserType::RAW_PIPE,
    "mType(%d) is not SENSOR_PIPE nor RAW_PIPE", mType);

  CAM_ULOGM_ASSERT(mainPipeStream,
    "mainPipeStream does not exist for mType(%d)", mType);
  CAM_ULOGM_ASSERT(deqListener,
    "deqListener does not exist for mType(%d)", mType);
  CAM_ULOGM_ASSERT(mId == deqListener->getId(), "mId mismatch");

  setRunning(true);

  auto inflightVideoNodes = std::make_tuple(
    std::vector<pipemgr::isp7::NodeId>(),
    std::vector<SharedV4L2Device>(),
    std::vector<ChannelId>());
  std::vector<AvailableNode> availableNodes;

  auto msg = (DynamicLog::level() > 0)
                 ? std::optional<std::stringstream>{""} : std::nullopt;

  while (1) {
    CAM_TRACE_FMT_BEGIN("Sensor::%d@deque.%s", mId,
      mainPipeStream->getEngine()->getName());

    // 1. wait in main pipestream for job or pipestream is stop/raw-switch off
    if (mType == UserType::SENSOR_PIPE)
      mainPipeStream->waitForJob(static_cast<isp7::SensorId>(mId));
    else  // mType == UserType::RAW_PIPE
      mainPipeStream->waitForRawPipeJob(mId);

    // 1-2. trap in Suspend CV or break loop when stopDequeLoop has been called
    if (!dequeLooping_.load(std::memory_order_acquire)) {
      CAM_TRACE_FMT_END();
      if (dequeSuspend_.load(std::memory_order_acquire)) {
        setRunning(false);  // after this line, stop(suspend) / raw-switch on
                            // can proceed
        std::unique_lock<std::mutex> _l(dequeSuspendLock_);
        LOGD("deque loop wait +");
        dequeSuspendCv_.wait(_l,
          [this]{ return !dequeSuspend_.load(std::memory_order_relaxed); });
        LOGD("deque loop wait -");
      } else {
        break;
      }
      // wake up from dequeSuspendCv_
      if (!dequeLooping_.load(std::memory_order_acquire))
        break;
      mainPipeStream = getMainPipeStream();  // re-acquire mainPipeStream
                                             // if need re-streaming
      CAM_ULOGM_ASSERT(mainPipeStream,
        "mainPipeStream does not exist for mType on re-streaming(%d)", mType);
      setRunning(true);
      continue;
    }

    // 2. find inflight node in enqueued job through job queue and pipestreams
    //    through job queue: for cross deque
    //    through pipestreams: for different channel video node
    //    inflightNodeIdMap: [NodeId <-> corresponding JobId for debug]
    JobInfoArray inflightMap = {};
    auto& [nodeIds, devices, chIds] = inflightVideoNodes;
    nodeIds.clear(); devices.clear(); chIds.clear(); availableNodes.clear();

    if (mType == UserType::SENSOR_PIPE)
      mainPipeStream->getInflightInfosBySensorId(
          static_cast<isp7::SensorId>(mId), inflightMap);
    else  // mType == UserType::RAW_PIPE
      mainPipeStream->getInflightInfosByRawPipeId(mId, inflightMap);

    for (const auto& [ch, pipeStream] : pipeStreams_) {
      pipeStream->getInflightVideoNodesByJobInfo(inflightMap, ch,
                                                 nodeIds, devices, chIds);
    }

    if (UNLIKELY(msg)) {
      msg->str("");
      msg->clear();
      *msg << "inflightVideoNodes:";
      for (int i = 0; i < nodeIds.size(); ++i) {
        *msg << " job("
             << JOB_NUM_BOTTOM_HALF(inflightMap[nodeIds[i]][chIds[i]].first)
             << ") reqFd(" << inflightMap[nodeIds[i]][chIds[i]].second
             << ") node(" << nodeIds[i] << ") ch(" << chIds[i] << ") /";
      }
    }

    // 3. poll all inflight capture video nodes
    int status = epoller_.adjustMonitoredFDs(devices);
    CAM_ULOGM_ASSERT(status == 0, "sensorId(%d) epoll_ctl fail with errno(%s)",
                                   mId, strerror(errno));
    std::pair<int, std::vector<epoll_event>*> pollStatus;
    bool hasError = false, noFileDescriptorsReady = false;
    int timeout_ms = 2000;
    // 3-1. poll until pollStatus is OK
    do {
      pollStatus = epoller_.Poll(timeout_ms);
      hasError = pollStatus.first == -1;
      noFileDescriptorsReady = pollStatus.first == 0;
    } while ([&, &nodeIds = nodeIds, &chIds = chIds]() -> bool {
      if (UNLIKELY(hasError || noFileDescriptorsReady)) {
        for (size_t i = 0; i < pollStatus.second->size(); ++i) {
          LOGE("VideoNodeGrabFrame %s sensorId(%d) nodeId(%d=%s) engine(%s) "
               JOB_PRI " requestFd(%d) %s",
            hasError ? strerror(errno) : "timeout",
            mId, nodeIds[i], StringProvider::toString(nodeIds[i]).c_str(),
            pipeStreams_.find(chIds[i])->second->getEngine()->getName(),
            JOB_NUM(inflightMap[nodeIds[i]][chIds[i]].first),
            inflightMap[nodeIds[i]][chIds[i]].second,
            !pipemgr_->requestLicenseMgr_->isInInfoSet(
              inflightMap[nodeIds[i]][chIds[i]].second) ?
            "isReleased" : "NotYetReleased");
        }
        mainPipeStream->dump();
        checkJobTimeout(inflightVideoNodes, noFileDescriptorsReady, timeout_ms);
        return true;
      }
      return false;
    }());

    // 4. deque video node if event is read to read and update availableNodes
    for (size_t i = 0; i < pollStatus.second->size(); ++i) {
      auto& status((*pollStatus.second)[i]);
      size_t idx = status.data.u32;
      bool hasDataToRead = (status.events & POLLIN)  == POLLIN;
      bool canWriteData  = (status.events & POLLOUT) == POLLOUT;
      if (hasDataToRead || canWriteData) {
        auto pipestream = pipeStreams_.find(chIds[idx]);
        availableNodes.emplace_back(nodeIds[idx], chIds[idx]);
        auto& [nodeId, chId, sequence, timestamp, badBuffer, deqStatus] =
            availableNodes.back();
        deqStatus = pipestream->second->dequeWithoutPoll(mId, nodeIds[idx],
                                             sequence, timestamp, badBuffer);
        if (UNLIKELY(deqStatus != 0 &&
                     dequeLooping_.load(std::memory_order_acquire))) {
          // [TOOD] May need to dump all info and trigger assertion
          LOGW("dequeWithoutPoll failed, but not under stream-off situation");
        }
      }
    }
    if (UNLIKELY(msg)) {
      *msg << " | availableNodes:";
      for (const auto& availableNode : availableNodes) {
        const auto& [nodeId, chId, sequence, timestamp, badBuffer, deqStatus] =
            availableNode;
        *msg << " job(" << JOB_NUM_BOTTOM_HALF(inflightMap[nodeId][chId].first)
             << ")/reqFd" << inflightMap[nodeId][chId].second
              << "node(" << nodeId << ")/" << "ch(" << chId << ")/"
              << "seq(" << sequence << ")/" << "ts(" << timestamp << ")/"
              << "bad(" << badBuffer << ")/" << "status(" << deqStatus << ")";
      }
      LOGD("sensorId(%u) %s", mId, msg->str().c_str());
    }

    // 5. callback to dequeListener
    // got next round deque if availableNodes is empty
    if (!availableNodes.empty()) {
      deqListener->deque(availableNodes);
    } else {
      int32_t bound = 10;
      LOGW("availableNodes is empty, sleep %dms", bound);
      std::this_thread::sleep_for(std::chrono::milliseconds(bound));
    }
    CAM_TRACE_FMT_END();
  }

  LOGD("sensorId(%u) deque thread exit", mId);
}

void DequeHelper::applyThreadSettings(std::unique_ptr<PerfOperator>& idlePerf) {
  // set thread scheduling policy to SCHED_OTHER and priority to max
  {
    const auto tid = syscall(SYS_gettid);
    const struct sched_param param {
      .sched_priority = ::sched_get_priority_max(SCHED_OTHER) };
    LOGD("valid priority range of SCHED_OTHER: %d - %d",
      sched_get_priority_min(SCHED_OTHER),
      sched_get_priority_max(SCHED_OTHER));

    if (LIKELY(::sched_setscheduler(0, SCHED_OTHER, &param) == 0)) {
      // NOTE: per Linux Programmer's Manual says,
      // clear errno prior to getpriority() call
      errno = 0;
      LOGD("thread(%ld) adjusts scheduling policy to %d and priority to %d",
        tid, ::sched_getscheduler(0), ::getpriority(PRIO_PROCESS, 0));
    } else {
      LOGW("thread(%ld) adjusts scheduling policy failed(%s), " \
        "current policy(%d)",
        tid, strerror(errno), ::sched_getscheduler(0));
    }
    // set nice value
    int ret = ::setpriority(PRIO_PROCESS, 0, NICE_CAMERA_P1_DEQUE);
    if (UNLIKELY(ret != 0))
      LOGW("setpriority cannot setpriority(%d) ret(%d)",
            NICE_CAMERA_P1_DEQUE, ret);
  }

  // set thread to idle preference
  idlePerf = Cam3PerfCtrl::getInstance()->enablePerTaskEASControl(
    gettid(), EEAS_PER_TASK_IDLEPREFER);

  // set thread name
  std::stringstream threadName;
  threadName << "CAM_P1";
  pthread_setname_np(pthread_self(), threadName.str().c_str());
  LOGD("threadName(%s) +", threadName.str().c_str());
  mtkcam_perfctrl_set_affinity();
  LOGD("threadName(%s) -", threadName.str().c_str());
}

void DequeHelper::checkJobTimeout(
    const std::tuple<std::vector<pipemgr::isp7::NodeId>,
                     std::vector<SharedV4L2Device>,
                     std::vector<ChannelId>>& noResponseLists,
    const bool isPollTimeout, int& pollInMs) {

  auto mainPipeStream = getMainPipeStream();

  // NOTE: We only focus on jobId_/requestFd_/node_data/timeoutMs fields.
  // It is acceptable to let object-slicing happen.
  PipeJob job;
  if (mType == UserType::SENSOR_PIPE) {
    CAM_ULOGM_ASSERT(mainPipeStream, "get mainPipeStream fail");
    job = mainPipeStream->frontJob(isp7::SensorId(mId)).first;
  } else {
    CAM_ULOGM_ASSERT(mainPipeStream, "get mainPipeStream fail");
    job = mainPipeStream->frontRawPipeJob(mId).first;
  }

  const auto tp = pipemgr_->requestLicenseMgr_->getTimePoint(
      job.getRequestFd());
  // means no valid recorded time-point (e.g. the property is switched to OFF)
  if (tp.time_since_epoch().count() == 0)
    return;

  const int durMs = std::chrono::duration_cast<std::chrono::milliseconds>(
                  std::chrono::steady_clock::now() - tp).count();
  LOGW_PTAG(
      mType == UserType::SENSOR_PIPE ? "MtkCam/SensorPipe" : "MtkCam/RawPipe",
      "deque", "pipeId(%u) " JOB_PRI " requestFd(%d) %s for %dms %s",
      mId, JOB_NUM(job.getJobId()), job.getRequestFd(),
      !pipemgr_->requestLicenseMgr_->isInInfoSet(job.getRequestFd()) ?
      "isReleased" : "NotYetReleased", durMs,
      pipemgr_->hasErrorRaised_.load(std::memory_order_acquire) ?
      "" : "(EVENT ERROR raised, please check it)");

  constexpr int basicTimeout = 19'000;  // basic timeout used in CamCtrl
  if (job.timeoutMs != basicTimeout)
    return;  // skip when job timeout is not basic timeout. Might be
             // long-exposure case or timeout is not provided from CamCtrl.

  if (durMs <= basicTimeout) {
    if (durMs >= basicTimeout - 2000)
      pollInMs = 500;  // poll frequently when job is about to timeout
    return;
  }

  // Overtime and no EVENT ERROR raised
  if (!pipemgr_->hasErrorRaised_.load(std::memory_order_acquire)) {
    // collect information for undone nodeIds in overtime job,
    // which has also polled before but no response
    std::string rawEngineInfo, camsvMrawInfo, *str;
    const auto& [nodes, devices, chIds] = noResponseLists;

    for (size_t i = 0; i < nodes.size(); ++i) {  // loop over no response list
      for (const auto& data : job.node_data) {   // check with eldest job
        // match and also undone
        if (data.id == nodes[i] && data.channelId == chIds[i] &&
            data.frame_done == BufferState::FRAME_UNDONE) {
          const auto engType =
              pipeStreams_.find(chIds[i])->second->getEngineType();

          str = (engType == EngineType::RAW)
              ? &rawEngineInfo
              : (engType == EngineType::CAMSV || engType == EngineType::MRAW)
                    ? &camsvMrawInfo
                    : nullptr;

          if (str) {
            // save which engine only once for RAW engine type,
            // in case log is too long
            bool skipEngineInfo = !str->empty() && engType == EngineType::RAW;
            auto name =
                pipeStreams_.find(chIds[i])->second->getEngine()->getName();

            if (!skipEngineInfo && name)
              *str = *str + " engine(" + name + ")";

            *str = *str + " nodeId(" + std::to_string(nodes[i]) + "="
                 + StringProvider::toString(nodes[i]) + ") /";
          }
          break;
        }
      }
    }

    str = !rawEngineInfo.empty() ? &rawEngineInfo
                                 : !camsvMrawInfo.empty() ? &camsvMrawInfo
                                                          : nullptr;
    if (UNLIKELY(!str || str->empty()))
      return;

    const bool isReleased =
         !pipemgr_->requestLicenseMgr_->isInInfoSet(job.getRequestFd());

    char buf[512] = {0};  // align Ulog ID_STRING_SIZE
    if (UNLIKELY(0 > snprintf(
        buf, sizeof(buf), "VideoNodeGrabFrame %s %sId(%d) " JOB_PRI
        " requestFd(%d) isReleased(%d) for %dms > 19000ms OVERTIME. "
        "List of undone nodes {%s}, search tid %d for more info.",
        isPollTimeout ? "timeout" : strerror(errno),
        mType == UserType::SENSOR_PIPE ? "sensor" : "rawPipe", mId,
        JOB_NUM(job.getJobId()), job.getRequestFd(), isReleased, durMs,
        str->c_str(), static_cast<int32_t>(gettid())))) {
      LOGW("snprintf failed");
      return;
    }

    LOGW_PTAG(
        mType == UserType::SENSOR_PIPE ? "MtkCam/SensorPipe" : "MtkCam/RawPipe",
        "deque", "%s", buf);

    // check again before trigger AEE
    if (kMtkAeeEnabled && dequeLooping_.load(std::memory_order_acquire) &&
        !pipemgr_->hasErrorRaised_.load(std::memory_order_acquire)) {
      NSCam::Utils::Aee::triggerAeeException("MtkCam/PipeMgr", NULL,
        "%s \nCRDISPATCH_KEY:%s", buf,
        !isReleased ? "Camcoordinator"
                    : !rawEngineInfo.empty() ? "Camsys"
                                             : "Camsv/MRaw");
    }
  }
}

}  // namespace isp7
}  // namespace pipemgr
}  // namespace camsys
}  // namespace NSCam
