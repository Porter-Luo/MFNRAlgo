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

#define LOG_TAG "MtkCam/SensorExternalIspPipe"

// customer define variable
#define INIT_REQUEST_NUM 3

#include <inttypes.h>
#include <pthread.h>
#include <sys/prctl.h>
#include <sys/resource.h>
#include <sched.h>

#include <internal/mtkcam-core/hw/camsys/pipe_mgr/utils/Log.h>
#include <internal/mtkcam-core/hw/camsys/pipe_mgr/isp7/PipeMgr.h>
#include <internal/mtkcam-core/hw/camsys/pipe_mgr/isp7/SensorExternalIspPipe.h>
#include <mtkcam-core/hw/external/IExternalIsp.h>
#include <mtkcam-interfaces/utils/std/Format.h>
#include <mtkcam-interfaces/def/PriorityDefs.h>

#include <chrono>
#include <memory>
#include <utility>

CAM_ULOG_DECLARE_MODULE_ID(MOD_PIPEMGR_BASIC)

namespace NSCam {
namespace camsys {
namespace pipemgr {
namespace isp7 {

using ::NSCam::external::ExternalIspEventListener;
using std::literals::chrono_literals::operator""ms;

SensorExternalIspPipe::SensorExternalIspPipe(
                                isp7::SensorId sensorId,
                                SensorToSensorInterfacePair sensorToSeninf,
                                std::shared_ptr<PipeMgr> pipeMgr)
    : SensorPipe(sensorId, sensorToSeninf, pipeMgr) {
    CAM_ULOGM_ASSERT(
      external::IExternalIsp::isExternalIspSupported(),
      "External ISP is not supported, please check it");

    auto externalIspPtr = external::IExternalIsp::loadModule();
    CAM_ULOGM_ASSERT(
      externalIspPtr, "cannot load external ISP module, please check it");

    mExternalIsp = externalIspPtr;
}

SensorExternalIspPipe::SensorExternalIspPipe(SensorExternalIspPipe&& sensorPipe)
    : SensorPipe(std::move(sensorPipe)),
      mExternalIsp(sensorPipe.mExternalIsp) {}

SensorExternalIspPipe::~SensorExternalIspPipe() {
  {
    std::lock_guard lock(mMtx);
    mStop = true;
  }
  mCV.notify_one();
  if (mThread.joinable()) {
    mThread.join();
  }
}

int32_t SensorExternalIspPipe::startSensor(SENSOR_STREAM_MODE mode) {
  // SensorPipe::startSensor();
  mExternalIsp->waitSensorStreamOn(getId(), mode);
  return 0;
}

int32_t SensorExternalIspPipe::stopSensor(SENSOR_STREAM_MODE mode) {
  mExternalIsp->waitIspStreamOff(getId());
  SensorPipe::stopSensor(mode);
  firstQueue = true;
  return 0;
}

int32_t SensorExternalIspPipe::start(
    std::shared_ptr<IEventListener> listener,
    std::shared_ptr<SensorPipeJobListener_T> jobListener) {
  // set external ISP event listener
  {
    auto extIspListener = std::make_unique<ExtIspEventListenerImpl>(*this);
    SensorPipe::setExternalIspEventListener(std::move(extIspListener));
  }

  return SensorPipe::start(std::move(listener), std::move(jobListener));
}

int32_t SensorExternalIspPipe::stop(StopOption opt) {
  auto ret = SensorPipe::stop(opt);

  // remove external ISP event listener
  {
    std::unique_ptr<ExtIspEventListenerImpl> emptyListener;
    SensorPipe::setExternalIspEventListener(std::move(emptyListener));
  }

  return ret;
}

int32_t SensorExternalIspPipe::enque(SensorPipeJob& job,
    std::unique_ptr<IRequestLicense>&& requestLicense) {
  {
    std::lock_guard lock(mMtx);
    mJobQ.emplace(std::move(job), std::move(requestLicense));
  }
  mCV.notify_one();
  return 0;
}

void SensorExternalIspPipe::task() {
  {
    pthread_setname_np(pthread_self(), "ExternalIsp");
    struct sched_param sched_p;
    ::sched_getparam(0, &sched_p);

    // (2) set policy/priority
    int policy = SCHED_RR;
    int priority = ::sched_get_priority_min(SCHED_RR);
    sched_p.sched_priority = priority;  //  Note: "priority" is nice value.
    ::sched_setscheduler(0, policy, &sched_p);
    setpriority(PRIO_PROCESS, 0, priority);
  }
  auto ensureExternalIspReady = [this](auto requestId) {
    int64_t msg = 0;
    SofEvent event;
    while (!mExternalIsp->isJobAccepted(requestId) && waitSof(msg, event)) {
    }
  };
  std::unique_lock lock(mMtx);
  while (true) {
    mCV.wait(lock, [this]() { return !mJobQ.empty() || mStop; });
    if (!mJobQ.empty()) {
      auto& [job, license] = mJobQ.front();
      lock.unlock();
      ensureExternalIspReady(job.getJobId() & 0x00000000FFFFFFFFu);
      SensorPipe::enque(job, std::move(license));
      if (firstQueue) {
        {
          std::unique_lock lock(mExtIspCamsysReadyMtx);
          mExtIspCamsysReadyCV.wait_for(
            lock, 500ms, [this]() {
              LOGW_IF(!mExtIspCamsysReady, "wait for camsys ready...");
              return mExtIspCamsysReady; });
          mExtIspCamsysReady = false;
        }
        SensorPipe::startSensor();
        firstQueue = false;
      }
      int32_t jobid = job.getJobId();
      uint32_t uJobid = uint32_t(jobid);
      if (uJobid >= INIT_REQUEST_NUM) {
        mExternalIsp->send3aResult(job.sensorId_, uint32_t(jobid), job);
      }
      CAM_ULOGMD("sensor:%d, Jobid:%d", job.sensorId_,
                 uint32_t(job.getJobId()));
      lock.lock();
      mJobQ.pop();
    } else {
      return;
    }
  }
}

void SensorExternalIspPipe::handleSensorTriggered(
  const mtk_cam_event_sensor_trigger& event) {
  {
    std::lock_guard<std::mutex> _l(stateLock_);
    if (state_ == SensorPipe::State::STREAM_OFF ||
        state_ == SensorPipe::State::STREAM_OFF_WITH_FRAME) {
      LOGW("sensor triggered happened after streamOff, flow skipped");
      return;
    }
  }

  // NOTE: please invokes the sensor triggered event handler thread here
  //
  //       use a worker thread to handle the sensor triggered event
  //       asynchronously to avoid blocking the event notification thread.
  //       otherwise, the streaming flow will be blocked

  return;
}

void SensorExternalIspPipe::handleExtIspCamsysReady() {
  // NOTE: the calling sequence of userspace is as follows:
  // 1. enque the first request
  // 2. stream on seninf/sensor
  //
  // and the calling sequence of kernel speace is as follows:
  // 3. receiving the first request
  // 4. composing the first request camsv
  // 5. trigger camsv cq done (register program done)
  // 6. camsv vf_en
  //
  // Since step 1 is asynchronous while step 2 must come after step 6,
  // we add this event and thereby guarantee
  // the calling sequence mentioned above.
  {
    std::lock_guard<std::mutex> _l(mExtIspCamsysReadyMtx);
    mExtIspCamsysReady = true;
  }

  mExtIspCamsysReadyCV.notify_one();
}

SensorExternalIspPipe::ExtIspEventListenerImpl::ExtIspEventListenerImpl(
  SensorExternalIspPipe& parent)
  : parent_(parent) {}

void SensorExternalIspPipe::ExtIspEventListenerImpl::onSensorTriggered(
  const mtk_cam_event_sensor_trigger& event) {
  parent_.handleSensorTriggered(event);
}

void SensorExternalIspPipe::ExtIspEventListenerImpl::onExtIspCamsysReady() {
  parent_.handleExtIspCamsysReady();
}

}  // namespace isp7
}  // namespace pipemgr
}  // namespace camsys
}  // namespace NSCam
