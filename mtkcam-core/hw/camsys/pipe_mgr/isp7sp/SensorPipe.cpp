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

#define LOG_TAG "MtkCam/SensorPipe"

#include <linux/videodev2.h>
#include <sched.h>
#include <sys/resource.h>
#include <sys/mman.h>
#include <sys/syscall.h>
#include <unistd.h>

#include <video/mtk_camera-v4l2-controls-7sp.h>
#include <video/mtk_camera-videodev2.h>

#include <internal/mtkcam-core/hw/camsys/pipe_mgr/isp7sp/PipeMgr.h>
#include <internal/mtkcam-core/hw/camsys/pipe_mgr/isp7sp/PipeStream.h>
#include <internal/mtkcam-core/hw/camsys/pipe_mgr/isp7sp/RequestLicenseMgr.h>
#include <internal/mtkcam-core/hw/camsys/pipe_mgr/isp7sp/SensorPipe.h>
#include <internal/mtkcam-core/hw/camsys/pipe_mgr/isp7sp/StringProvider.h>
#include <internal/mtkcam-core/hw/camsys/pipe_mgr/isp7sp/DequeHelper.h>
#include <internal/mtkcam-core/hw/camsys/pipe_mgr/utils/Log.h>
#include <internal/mtkcam-core/hw/camsys/pipe_mgr/isp7sp/ISPVersionAdaptor.h>
#include <mtkcam-core/hw/camsys/pipe_mgr/isp7/IEventListener.h>
#include <mtkcam-core/hw/camsys/pipe_mgr/isp7/IRequestLicense.h>
#include <mtkcam-core/hw/external/ExternalIspEventListener.h>
#include <mtkcam-core/utils/Compiler.h>
#include <mtkcam-interfaces/utils/imgbuf/IImageBuffer.h>
#include <mtkcam-interfaces/utils/std/Trace.h>
#include <mtkcam-interfaces/utils/std/TypeTraits.h>
#include <mtkcam-interfaces/utils/sys/FileDescriptor.h>
#include <mtk_cam-meta.h>

#include <optional>
#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cstddef>
#include <limits>
#include <map>
#include <memory>
#include <sstream>
#include <string>
#include <tuple>
#include <utility>
#include <vector>

CAM_ULOG_DECLARE_MODULE_ID(MOD_PIPEMGR_BASIC)

namespace NSCam {
namespace camsys {
namespace pipemgr {
namespace isp7 {

using ::NSCam::external::ExternalIspEventListener;
using ::NSCam::utils::sys::FileDescriptor;

SensorPipe::SensorPipe(isp7::SensorId sensorId, int32_t openId,
                       SensorToSensorInterfacePair sensorToSeninf,
                       std::shared_ptr<PipeMgr> pipeMgr)
    : openId_(openId),
      sensorToSeninf_(sensorToSeninf),
      pipemgr_(pipeMgr),
      state_(SensorPipe::State::INIT),
      sensorId_(sensorId),
      sensorPipePrefix_("PipeMgr.SP(" + std::to_string(sensorId_) + ")."),
      eventHandler_(new EventHandlerImpl(*this)) {
  ::memset(&scenario_, 0, sizeof(scenario_));
}

SensorPipe::SensorPipe(SensorPipe&& sensorPipe)
    : sensorToSeninf_(sensorPipe.sensorToSeninf_),
      pipemgr_(std::move(sensorPipe.pipemgr_)),
      state_(SensorPipe::State::INIT),
      sensorId_(sensorPipe.sensorId_),
      sensorPipePrefix_("PipeMgr.SP(" + std::to_string(sensorId_) + ")."),
      eventHandler_(new EventHandlerImpl(*this)) {
  openId_.store(sensorPipe.openId_, std::memory_order_release);
  ::memset(&scenario_, 0, sizeof(scenario_));
}

SensorPipe::~SensorPipe() {
  LOGD("sensorId(%d)", sensorId_);
}

/**
 * Retrieve the sensor id
 *
 * @return sensor id
 */
uint32_t SensorPipe::getId() {
  return sensorId_;
}

/**
 * Start sensor streaming
 * Make sensor streaming long before camsys streaming for better
 * exposure performance of 1st frame.
 *
 * @return status code
 */
int32_t SensorPipe::startSensor(SENSOR_STREAM_MODE mode) {
  auto tag = sensorPipePrefix_ + __FUNCTION__;
  CAM_TRACE_NAME(tag.c_str());

  LOGD("SENSOR_STREAM_MODE(%d)", mode);

  int32_t status = static_cast<int32_t>(EPipeMgr::NO_ERROR);
  const auto seninf = getSensorInterface();

  struct mtk_seninf_s_stream sStream;
  sStream.enable = 1;
  sStream.stream_mode = static_cast<stream_mode>(mode);

  struct v4l2_ext_control ext_ctrl;
  ext_ctrl.id = V4L2_CID_MTK_SENINF_S_STREAM;
  ext_ctrl.size = sizeof(mtk_seninf_s_stream);
  ext_ctrl.ptr = &sStream;

  status = pipemgr_->setControl(seninf, &ext_ctrl, -1);
  return status;
}

/**
 * Stop sensor streaming
 *
 * @return status code
 */
int32_t SensorPipe::stopSensor(SENSOR_STREAM_MODE mode) {
  auto tag = sensorPipePrefix_ + __FUNCTION__;
  CAM_TRACE_NAME(tag.c_str());

  LOGD("SENSOR_STREAM_MODE(%d)", mode);

  int32_t status = static_cast<int32_t>(EPipeMgr::NO_ERROR);
  const auto seninf = getSensorInterface();

  struct mtk_seninf_s_stream sStream;
  sStream.enable = 0;
  sStream.stream_mode = static_cast<stream_mode>(mode);

  struct v4l2_ext_control ext_ctrl;
  ext_ctrl.id = V4L2_CID_MTK_SENINF_S_STREAM;
  ext_ctrl.size = sizeof(mtk_seninf_s_stream);
  ext_ctrl.ptr = &sStream;

  status = pipemgr_->setControl(seninf, &ext_ctrl, -1);
  return status;
}

/**
 * Start camsys streaming  [TO BE REMOVED]
 * In camsys driver, it will also try to make sensor streaming while
 * startSensor() is not called beforehand.
 *
 * @return status code
 */
int32_t SensorPipe::start() {
  return start(nullptr, nullptr);
}

/**
 * Start camsys streaming
 * In camsys driver, it will also try to make sensor streaming while
 * startSensor() is not called beforehand.
 *
 * @return status code
 */
int32_t SensorPipe::start(std::shared_ptr<IEventListener> listener,
                        std::shared_ptr<SensorPipeJobListener_T> jobListener) {
  auto tag = sensorPipePrefix_ + __FUNCTION__;
  CAM_TRACE_NAME(tag.c_str());
  int32_t status = NSCam::toLiteral(EPipeMgr::NO_ERROR);
  {
    // TODO(MTK): check if can be replaced with a standalone lock
    //            (e.g. startLock)
    std::scoped_lock _lk(pipeStreamLock_, slavePipeStreamsLock_);

    auto pipeStream = getBoundPipeStreamLocked(CHANNEL_ID_IMG0);
    if (UNLIKELY(!pipeStream)) {
      LOGE("sensorId(%d) no pipestream or switch to another sensor", sensorId_);
      return NSCam::toLiteral(EPipeMgr::NO_OPERATION);
    }

    if (UNLIKELY(pipemgr_->isEnableBufferDump(pipeStream->getEngineType())))
      startDataDumpLocked();

    if (!dequeHelper_) {
      dequeHelper_ = std::make_shared<DequeHelper>(pipemgr_->mLogdEn,
        UserType::SENSOR_PIPE, sensorId_, pipemgr_);
    }
    auto dequeListener = std::make_unique<DequeListenerImpl>(*this);
    dequeHelper_->appendDequeListener(std::move(dequeListener));

    dequeHelper_->setPipeStream(CHANNEL_ID_IMG0, pipeStream);
    for (auto& [channelId, pipestream] : slavePipeStreams_) {
      dequeHelper_->setPipeStream(channelId, pipestream);
    }

    dequeHelper_->startDequeLoop();

    status = pipemgr_->start(sensorId_, CHANNEL_ID_IMG0);
    for (auto& [channelId, pipestream] : slavePipeStreams_) {
      status = pipemgr_->start(sensorId_, channelId);
    }

    dequeHelper_->waitIsRunning(true);

    {
      std::lock_guard<std::mutex> _l(scenLock_);
      if (SceneUtil::isSlowMotion(scenario_) && pipemgr_->isBatchTimeEnable())
        batchTimeEn_ = true;
      else
        batchTimeEn_ = false;
    }

    // keep evtListener for notifying events
    {
      std::lock_guard<std::mutex> _l(userListenerLock_);
      userListener_ = listener;
    }

    {
      std::lock_guard<std::mutex> _l(jobListenerLock_);
      jobListener_ = jobListener;
    }

    {
      std::lock_guard<std::mutex> _l(stateLock_);
      if (status == NSCam::toLiteral(EPipeMgr::NO_ERROR) ||
          (pipeStream->isActive())) {
        if (state_ == SensorPipe::State::INIT ||
            state_ == SensorPipe::State::STREAM_OFF)
          state_ = SensorPipe::State::STREAM_ON;
        else if (state_ == SensorPipe::State::STREAM_OFF_WITH_FRAME)
          state_ = SensorPipe::State::STREAM_ON_WITH_FRAME;
      }

      {
        // NOTE: exclude RAW switch case since event thread is active
        // and event listener can be appended twice.
        if (!isFirstLaunchAndSwitching_) {
          auto listener = std::make_unique<EventAvailableListenerImpl>(*this);
          pipeStream->appendEventAvailableListener(std::move(listener));
          LOGD("sensorId(%d) engine(%s) append event listener",
             sensorId_, pipeStream->getEngine()->getName());
        } else {
          LOGW("sensorId(%d) engine(%s) no need to append event listener",
             sensorId_, pipeStream->getEngine()->getName());
          isFirstLaunchAndSwitching_ = false;
        }
      }

      if (pipemgr_->isEnableBufferDump(pipeStream->getEngineType())) {
        dataDumpThread_ = std::thread([this]() { dataDumpHandler(); });
      }
    }
  }

  return status;
}

/**
 * Stop streaming
 *
 * @return status code
 */
int32_t SensorPipe::stop(StopOption opt) {
  CAM_TRACE_NAME_FMT(CAM_TRACE_ENABLED(), "%s%s(%s)",
    sensorPipePrefix_.c_str(), __FUNCTION__,
    StringProvider::toString(StopOption(opt)).c_str());

  bool hasPipeStream = true;
  auto pipeStream = getBoundPipeStream(CHANNEL_ID_IMG0);
  if (UNLIKELY(!pipeStream)) {
    LOGW("sensorId(%d) no pipestream or switch to another sensor", sensorId_);
    hasPipeStream = false;
  }

  // check RequestLicense before we call all videoNode's stop
  checkLicenseInQue();

  int32_t status = NSCam::toLiteral(EPipeMgr::NO_ERROR);

  {
    CAM_TRACE_NAME("waitStateLock");
    std::lock_guard<std::mutex> _l(stateLock_);
    if (state_ == SensorPipe::State::STREAM_ON ||
        state_ == SensorPipe::State::STREAM_ON_WITH_FRAME) {
      state_ = SensorPipe::State::STREAM_OFF_IN_PROGRESS;
    }
  }

  // wait for ESD recovery
  std::unique_lock<std::mutex> _esdL(esdRecoveryLock_);
  esdRecoveryCv_.wait(_esdL,
      [&]{ return !isHandlingEsdRecovery_.load(std::memory_order_acquire); });

  bool exit = opt == StopOption::RELEASE_ALL ? true : false;
  if (dequeHelper_)
    dequeHelper_->stopDequeLoop(exit);

  if (LIKELY(hasPipeStream)) {
    /* stream off all video nodes */
    {
      std::lock_guard<std::shared_mutex> _l(pipeStreamLock_);
      status = pipemgr_->stop(
        sensorId_, CHANNEL_ID_IMG0, SP_STREAM_OFF, opt);
    }
    {
      std::lock_guard<std::shared_mutex> _l(slavePipeStreamsLock_);
      for (auto& [channelId, pipestream] : slavePipeStreams_)
        status = pipemgr_->stop(sensorId_, channelId, SP_STREAM_OFF, opt);
    }

    /* transit state for all pipeStreams */
    {
      std::lock_guard<std::shared_mutex> _l(pipeStreamLock_);
      status = pipemgr_->stop(sensorId_, CHANNEL_ID_IMG0, SP_STATE_TRANSITION,
                              opt);
    }
    {
      std::lock_guard<std::shared_mutex> _l(slavePipeStreamsLock_);
      for (auto& [channelId, pipestream] : slavePipeStreams_)
        status = pipemgr_->stop(sensorId_, channelId, SP_STATE_TRANSITION, opt);
    }

    pipeStream->removeEventAvailableListener();
  }

  // Once raw streamOffed, no dump event will be sent to userspace.
  dataDumping_.store(false, std::memory_order_release);
  {
    std::unique_lock<std::mutex> _ddl(dataDumpLock_);
    dataDumpCv_.notify_one();
  }

  if (dequeHelper_) {
    if (exit) {
      dequeHelper_->exitDequeLoop();
      dequeHelper_->removeDequeListener();
      dequeHelper_->resetPipeStream();
    } else {
      dequeHelper_->waitIsRunning(false);
    }
  }

  {
    std::lock_guard<std::mutex> _l(sofEventListLock_);
    sofEventList_.clear();
  }

  {
    std::lock_guard<std::mutex> _l(requestDrainedEventListLock_);
    requestDrainedEventList_.clear();
  }

  // remove evtListener on stop
  {
    std::lock_guard<std::mutex> _l(userListenerLock_);
    userListener_ = nullptr;
  }

  {
    std::lock_guard<std::mutex> _l(jobListenerLock_);
    jobListener_ = nullptr;
  }

  isPrevFrmMaster_.store(false, std::memory_order_release);
  validFd_.store(-1, std::memory_order_release);
  if (pipeStream)
    pipeStream->setValidFd(-1);
  resetBufferIdxCache_.store(0, std::memory_order_release);
  isCheckInitSetting_.store(false, std::memory_order_release);

  // TODO(MTK): should we return here if not sastifying the state transition?
  {
    CAM_TRACE_NAME("waitStateLock");
    std::lock_guard<std::mutex> _l(stateLock_);
    if (state_ == SensorPipe::State::STREAM_OFF_IN_PROGRESS)
      state_ = SensorPipe::State::STREAM_OFF;

    /* clean job queue */
    LOGD("sensorId(%d) clean job start, hasPipeStream(%d) stopOption(%s)",
          sensorId_, hasPipeStream,
          StringProvider::toString(StopOption(opt)).c_str());

    if (LIKELY(hasPipeStream)) {
      do {
        const auto[pipeJob, hasFrontJob] = pipeStream->frontJob(sensorId_);
        if (!hasFrontJob)
          break;

        pipeStream->deregisterJob(pipeJob);
      } while (true);
    }

    bool gotJob = false;
    do {
      SensorPipeJob pipeJob;
      gotJob = dumpJobQue_.get(0, pipeJob, true);
      if (gotJob)
        dumpJobQue_.del(pipeJob.getJobId());
    } while (gotJob);
  }

  if (LIKELY(hasPipeStream)) {
    /* unbind all pipeStreams */
    {
      std::lock_guard<std::shared_mutex> _l(pipeStreamLock_);
      status = pipemgr_->stop(
        sensorId_, CHANNEL_ID_IMG0, SP_UNBIND, opt);
    }
    {
      std::lock_guard<std::shared_mutex> _l(slavePipeStreamsLock_);
      for (auto& [channelId, pipestream] : slavePipeStreams_)
        status = pipemgr_->stop(sensorId_, channelId, SP_UNBIND, opt);
    }
  }

  {
    std::lock_guard<std::mutex> _l(usedRequestFdsLock_);
    // close request file descriptor directly
    for (auto fd : usedRequestFds_)
      tryRecycle(fd, true);
    usedRequestFds_.clear();
  }

  {
    CAM_TRACE_NAME("waitDataDumpThread");
    if (dataDumpThread_.joinable())
      dataDumpThread_.join();
  }

  LOGD("sensorId(%d) clean job end", sensorId_);

  return status;
}

/**
 * Set specific sensor control with control lock
 *
 * @param[in] setting: sensor control setting
 * @param[in] requestFd: request fd
 * @return status code
 */
int32_t SensorPipe::setSensorControl(mtk_sensor_driver_control setting,
                                     int32_t requestFd) {
  CAM_TRACE_NAME_FMT(CAM_TRACE_ENABLED(), "%s%s",
    sensorPipePrefix_.c_str(), __FUNCTION__);

  int32_t status = (int32_t)EPipeMgr::NO_ERROR;

  if (state_ != SensorPipe::State::STREAM_ON &&
      state_ != SensorPipe::State::STREAM_ON_WITH_FRAME)
    requestFd = -1;

  status = setSensorControlInternal(setting, requestFd);

  if (UNLIKELY(requestFd == -1 && pipemgr_->mLogdEn))
    LOGD("[Initial Setting] sensorId(%d) {%s} SensorCtrl{%s}",
        sensorId_, StringProvider::toString(scenario_).c_str(),
        StringProvider::toString(setting).c_str());

  if (requestFd == -1) {  // store fps & exposure for checking purpose
    std::lock_guard _l(initSensorSettingLock_);
    initSensorSetting_ = setting;
    isCheckInitSetting_.store(true, std::memory_order_release);
  }

  return status;
}

void SensorPipe::applyInitCheck(const mtk_sensor_driver_control& setting) {
  auto isExposureSame = [](const auto& init, const auto& test) {
    if (init.cnt != test.cnt)
      return false;
    for (int idx = 0; idx < AE_EXP_MODE_MAX_T; ++idx) {
      if (init.table[idx].mode > 0 || test.table[idx].mode > 0) {
        if (init.table[idx].exposure_line != test.table[idx].exposure_line)
          return false;
        if (init.table[idx].afe_gain != test.table[idx].afe_gain)
          return false;
      }
    }
    return true;
  };

  bool isSame = true;
  {
    std::lock_guard _l(initSensorSettingLock_);
    if (setting.frame_rate > 0 && initSensorSetting_.frame_rate > 0)
      isSame &= (initSensorSetting_.frame_rate == setting.frame_rate);

    if (setting.exposure.cnt > 0 && !setting.hint_only &&
        initSensorSetting_.exposure.cnt > 0 && !initSensorSetting_.hint_only) {
      isSame &= isExposureSame(setting.exposure, initSensorSetting_.exposure);
    }

    if (!isSame) {
      LOGW_P("enque", "sensorId(%d) 1st enque setting{%s} is different "
             "from Initial setting{%s} about FPS or Exposure, "
             "which means it may not take effect.",
             sensorId_, StringProvider::toString(setting).c_str(),
             StringProvider::toString(initSensorSetting_).c_str());
    }
  }
  isCheckInitSetting_.store(false, std::memory_order_release);
}

int32_t SensorPipe::setSensorControlInternal(mtk_sensor_driver_control& setting,
                                             int32_t requestFd) {
  CAM_TRACE_NAME_FMT(CAM_TRACE_ENABLED(), "%s%s",
    sensorPipePrefix_.c_str(), __FUNCTION__);

  std::lock_guard<std::mutex> _l(sensorControlLock_);

  int32_t status = (int32_t)EPipeMgr::NO_ERROR;
  int32_t request_fd = requestFd;
  uint32_t exp_cnt = setting.exposure.cnt;

  if (exp_cnt > 0 && !setting.hint_only) {
    status = pipemgr_->setExposure(sensorId_, *pipeStream_, setting,
                                   scenario_, request_fd);
    if (UNLIKELY(status != (int32_t)EPipeMgr::NO_ERROR))
      return status;
  }

  std::tuple<uint32_t, int64_t> controlTable[] = {
      {V4L2_CID_MTK_MAX_FPS, setting.frame_rate},
      {V4L2_CID_MTK_ANTI_FLICKER, setting.flicker_adjustment},
      {V4L2_CID_TEST_PATTERN, setting.test_pattern},
      {V4L2_CID_FSYNC_ASYNC_MASTER,
        (setting.master_sensor &&
         !isPrevFrmMaster_.load(std::memory_order_acquire)) ? 1 : 0},
  };

  bool needTestPatternColor = false;
  for (auto& [scid, value] : controlTable) {
    // set control
    SensorControl control;
    control.id = scid;
    control.value = value;

    bool immediate = true;
    if (request_fd >= 0) {
      control.request_fd = request_fd;
      immediate = false;
    }

    switch (scid) {
      case V4L2_CID_TEST_PATTERN:
      case V4L2_CID_MTK_MAX_FPS:
      case V4L2_CID_FSYNC_ASYNC_MASTER:
      case V4L2_CID_MTK_ANTI_FLICKER: {
        if ((scid == V4L2_CID_MTK_MAX_FPS && value <= 0) ||
            (scid == V4L2_CID_TEST_PATTERN && value < 0) ||
            (scid == V4L2_CID_FSYNC_ASYNC_MASTER && value == 0))
          break;

        bool verbose = (scid == V4L2_CID_FSYNC_ASYNC_MASTER);
        status = pipemgr_->setControl(sensorToSeninf_.first, control, false,
                                      immediate, verbose);
        if (status != (int32_t)EPipeMgr::NO_ERROR)
          return status;

        if (scid == V4L2_CID_TEST_PATTERN && setting.test_pattern_data.valid)
          needTestPatternColor = true;
        break;
      }
      default: {
        LOGD("sensorId(%d) not supported control id(%u)",
             sensorId_, control.id);
        status = -EPERM;
        break;
      }
    }
  }

  // cache if last setting is master
  isPrevFrmMaster_.store(setting.master_sensor, std::memory_order_release);

  auto setSubdevControl = [&] (auto&& subdev, auto& ext_ctrl,
                              int32_t requestFd) {
    std::shared_ptr<V4L2Subdevice> subDevice;
    subdev->getDevice((std::shared_ptr<V4L2Device>&)subDevice);
    CAM_ULOGM_ASSERT(subDevice, "Get subDevice fail!");
    DLOGD("sensorId(%d) ==%s :subDevice->SetControl== %s",
          sensorId_, subdev->getName(),
          StringProvider::toString((CtrlId)ext_ctrl.id).c_str());
    return subDevice->SetControl(&ext_ctrl, requestFd);
  };

  if (needTestPatternColor) {
    // set control
    struct v4l2_ext_control ext_ctrl;
    struct mtk_test_pattern_data colorInfo = {
      .Channel_R = static_cast<uint32_t>(setting.test_pattern_data.Channel_R),
      .Channel_Gr = static_cast<uint32_t>(setting.test_pattern_data.Channel_Gr),
      .Channel_Gb = static_cast<uint32_t>(setting.test_pattern_data.Channel_Gb),
      .Channel_B = static_cast<uint32_t>(setting.test_pattern_data.Channel_B),
    };

    memset(&ext_ctrl, 0, sizeof(ext_ctrl));

    ext_ctrl.id = V4L2_CID_MTK_SENSOR_TEST_PATTERN_DATA;
    ext_ctrl.size = sizeof(colorInfo);
    ext_ctrl.ptr = &colorInfo;

    auto subDevEntity = getSensor();
    status = setSubdevControl(subDevEntity, ext_ctrl, request_fd);
    if (UNLIKELY(status != NSCam::toLiteral(EPipeMgr::NO_ERROR))) {
      LOGE("sensorId(%d) : SetControl :%s with color data failed error:%s",
           sensorId_, StringProvider::toString((CtrlId)ext_ctrl.id).c_str(),
           strerror(errno));
      return status;
    }
  }

  if (setting.awb_gain_valid) {
    // set control
    struct v4l2_ext_control ext_ctrl;
    memset(&ext_ctrl, 0, sizeof(ext_ctrl));

    ext_ctrl.id = V4L2_CID_MTK_AWB_GAIN;
    ext_ctrl.size = sizeof(setting.awb_gain);
    ext_ctrl.ptr = &(setting.awb_gain);

    auto subDevEntity = getSensor();
    status = setSubdevControl(subDevEntity, ext_ctrl, request_fd);
    if (UNLIKELY(status != NSCam::toLiteral(EPipeMgr::NO_ERROR))) {
      LOGE("sensorId(%d) : SetControl :%s with awb gain failed error:%s",
           sensorId_, StringProvider::toString((CtrlId)ext_ctrl.id).c_str(),
           strerror(errno));
      return status;
    }
  }

  return status;
}

/**
 * Drain the in-flight request(s) from the CAMSYS kernel driver.
 *
 * @return status EPipeMgr::NO_ERROR if success
 *                EPipeMgr::NO_OPERATION if no pipestream exists
 *                EPipeMgr::ERROR for unknown error
 */
int32_t SensorPipe::drain() {
  auto tag = sensorPipePrefix_ + __FUNCTION__;
  CAM_TRACE_NAME(tag.c_str());

  int32_t status = NSCam::toLiteral(EPipeMgr::NO_ERROR);

  auto pipeStream = getBoundPipeStream(CHANNEL_ID_IMG0);
  if (UNLIKELY(!pipeStream)) {
    LOGE("sensorId(%d) no pipestream or switch to another sensor", sensorId_);
    return NSCam::toLiteral(EPipeMgr::NO_OPERATION);
  }

  {
    std::unique_lock<std::mutex> _l(drainLock_);
    drainCv_.wait(_l, [&] {
      if (pipeStream->hasJob(sensorId_)) {
        LOGD("sensorId(%d) is leaving, PipeStream job left(%zu)",
              sensorId_, pipeStream->jobAmount());
        pipeStream->dumpJobQueue();
        return false;
      }

      const auto jobLeft = pipeStream->jobAmount();
      LOGD("sensorId(%d) is drained, PipeStream job left(%zu)",
        sensorId_, jobLeft);
      if (jobLeft != 0)
        pipeStream->dumpJobQueue();

      return true;
    });
  }

  // notify the calling thread blocked in ISensorPipe::waitUntilDrain()
  status = pipeStream->notify();

  return status == 0 ?
    NSCam::toLiteral(EPipeMgr::NO_ERROR) : NSCam::toLiteral(EPipeMgr::ERROR);
}

/**
 * Wait for the in-flight request(s) to be de dequeued from
 * the CAMSYS kernel driver.
 *
 * @return status EPipeMgr::NO_ERROR if success
 *                EPipeMgr::NO_OPERATION if no pipestream exists
 *                EPipeMgr::ERROR for unknown error
 */
int32_t SensorPipe::waitUntilDrain() {
  auto tag = sensorPipePrefix_ + __FUNCTION__;
  CAM_TRACE_NAME(tag.c_str());

  int32_t status = NSCam::toLiteral(EPipeMgr::NO_OPERATION);

  auto pipeStream = getBoundPipeStream(CHANNEL_ID_IMG0);
  if (UNLIKELY(!pipeStream)) {
    LOGE("sensorId(%d) no pipestream or switch to another sensor", sensorId_);
    return NSCam::toLiteral(EPipeMgr::NO_OPERATION);
  }

  // NOTE: a valid waitUntilDrain() call should meet suspend/resume use case
  LOGD("sensorId(%d) is waiting for PipeStream to be drained...", sensorId_);
  status = pipeStream->wait();
  LOGD("PipeStream is drained, here we go for sensorId(%d)", sensorId_);

  return status == 0 ?
    NSCam::toLiteral(EPipeMgr::NO_ERROR) : NSCam::toLiteral(EPipeMgr::ERROR);
}

/**
 * A notification of the last enque done.
 *
 * NOTE: This method is specific for RAW switch use case.
 *
 * @return status EPipeMgr::NO_ERROR if success
 *                EPipeMgr::NO_OPERATION if no bounded PipeStream instance
 *                EPipeMgr::ERROR for unknown error
 */
EPipeMgr SensorPipe::signalLastEnqueDone() {
  auto pipeStream = getBoundPipeStream(CHANNEL_ID_IMG0);
  if (UNLIKELY(!pipeStream)) {
    LOGE("sensorId(%d) no pipestream or switch to another sensor", sensorId_);
    return EPipeMgr::NO_OPERATION;
  }

  LOGD("sensorId(%d) received signalLastEnqueDone", sensorId_);

  isPrevFrmMaster_.store(false, std::memory_order_release);
  isLastEnqueRaised_.store(true, std::memory_order_release);

  return EPipeMgr::NO_ERROR;
}

/**
 * A notification of the last deque done.
 * The bounded PipeStream instance is removed after
 * this invocation.
 *
 * NOTE: This method is specific for RAW switch use case and
 * should be called by the switch-from SensorPipe user.
 *
 * @return status EPipeMgr::NO_ERROR if success
 *                EPipeMgr::ERROR for unknown error
 */
EPipeMgr SensorPipe::signalLastDequeDone() {
  auto pipeStream = getBoundPipeStream(CHANNEL_ID_IMG0);
  if (UNLIKELY(!pipeStream)) {
    LOGE("sensorId(%d) no pipestream or switch to another sensor", sensorId_);
    return EPipeMgr::NO_OPERATION;
  }

  if (dequeHelper_) {
    dequeHelper_->stopDequeLoop(false);
    pipeStream->notifyForJob(sensorId_);
  }

  LOGD("remove engine(%s) from sensorId(%d)",
    pipeStream->getEngine()->getName(), sensorId_);
  setBoundPipeStream(CHANNEL_ID_IMG0, nullptr);
  {
    std::lock_guard<std::shared_mutex> _l(slavePipeStreamsLock_);
    for (auto& [channelId, pipestream] : slavePipeStreams_) {
      if (pipestream) {
        LOGD("remove engine(%s) from sensorId(%d)",
          pipestream->getEngine()->getName(), sensorId_);
        setBoundPipeStreamLocked(channelId, nullptr);
      }
    }
  }

  isLastEnqueRaised_.store(false, std::memory_order_release);

  return EPipeMgr::NO_ERROR;
}

int32_t SensorPipe::setTgFlash(struct isp7::mtk_flash_driver_control* param,
                               int32_t request_fd) {
  auto pipeStream = getBoundPipeStreamLocked(CHANNEL_ID_IMG0);
  if (UNLIKELY(!pipeStream)) {
    LOGE("sensorId(%d) no pipestream or switch to another sensor", sensorId_);
    return NSCam::toLiteral(EPipeMgr::NO_OPERATION);
  }

  SharedMediaEntity subDevEntity;
  struct v4l2_ext_control ext_ctrl;
  struct mtk_cam_tg_flash_config flash_cfg;
  std::shared_ptr<V4L2Subdevice> subDevice;
  struct media_entity_desc entityDesc;
  std::string entityName;

  int32_t status = (int32_t)EPipeMgr::NO_ERROR;

  memset(&ext_ctrl, 0, sizeof(ext_ctrl));
  ext_ctrl.id = V4L2_CID_MTK_CAM_TG_FLASH_CFG;
  ext_ctrl.size = sizeof(flash_cfg);
  ext_ctrl.ptr = &flash_cfg;

  flash_cfg.flash_enable = param->enable;
  flash_cfg.flash_mode = param->mode;
  flash_cfg.flash_pluse_num = param->pulse_number;
  flash_cfg.flash_offset = param->offset;
  flash_cfg.flash_high_width = param->high_width;
  flash_cfg.flash_low_width = param->low_width;
  flash_cfg.flash_light_id = param->device_id;

  subDevEntity = pipeStream->getEngine();
  subDevEntity->getDevice((std::shared_ptr<V4L2Device>&)subDevice);
  subDevEntity->getEntityDesc(entityDesc);
  entityName = entityDesc.name;
  entityName = entityName + " :subDevice->SetControl";

  DLOGD(
      "sensorId(%d):%s: tg flash: "
      "en(%d),id(%d),mode(%d),pulse(%d),offset(%d),h_width(%d),l_width(%d)",
      sensorId_, entityName.c_str(), param->enable, param->device_id,
      param->mode, param->pulse_number, param->offset, param->high_width,
      param->low_width);
  CAM_ULOGM_ASSERT(subDevice, "Get subDevice fail!");
  status = subDevice->SetControl(&ext_ctrl, request_fd);
  if (status != (int32_t)EPipeMgr::NO_ERROR) {
    LOGE("sensorId(%d):%s: tg flash failed, %s. "
         "en(%d),id(%d),mode(%d),pulse(%d),offset(%d),h_width(%d),l_width(%d)",
         sensorId_, entityName.c_str(), strerror(errno),
         param->enable, param->device_id, param->mode, param->pulse_number,
         param->offset, param->high_width, param->low_width);
  }

  return status;
}

void SensorPipe::setFrameSyncCtrl(FrameSyncSwitch fs, int32_t request_fd) {
  SensorControl control;

  control.id = V4L2_CID_FRAME_SYNC;
  control.value = fs;
  control.request_fd = request_fd;
  int32_t res = pipemgr_->setControl(getSensor(), control, false, false, true);
  if (UNLIKELY(res != NSCam::toLiteral(EPipeMgr::NO_ERROR)))
    LOGE("frame sync switch set(%llu) error with errorCode(%d)",
         control.value, res);
}

std::string SensorPipe::getBatchFDFailedMsg(
  const int32_t& fd1, const int32_t& fd2, const char* scen,
  const SensorPipeJob& job, const NodeId& nodeId) {
  std::string s;
  s = s + "should use a BLOB with same fd under " + (scen ? scen : "") + ". "
    + "Get different bufferFd(" + std::to_string(fd1) + " and "
    + std::to_string(fd2) + ") for " + StringProvider::toString(nodeId) + ". "
    + "jobId(" + std::to_string(JOB_NUM_TOP_HALF(job.getJobId())) + "|"
    + std::to_string(JOB_NUM_BOTTOM_HALF(job.getJobId())) + ") PipeJob: ";

  for (const auto& data : job.node_data) {
    if (data.id == nodeId && data.img_buf)
      s = s + std::to_string(data.channelId) + ":" + std::to_string(data.id)
        + "_FD:" + std::to_string(data.img_buf->getFD(0)) + " ";
  }
  return s;
}

void SensorPipe::verifyMultiExpFDs(
  const BufFdArray& fds, const SensorPipeJob& job, const NodeId& nodeId) {
  auto toFdInfo = [&job, &nodeId] {
    std::string s;
    for (const auto& data : job.node_data) {
      if (data.id == nodeId && data.img_buf)
        s = s + std::to_string(data.channelId) + ":" + std::to_string(data.id)
          + "_FD:" + std::to_string(data.img_buf->getFD(0)) + " ";
    }
    return s;
  };

  int realfdCnt = 0;
  for (const auto& ele : fds) {
    if (ele == -1)
      break;
    ++realfdCnt;
  }
  // either `batch buffer` use case or `multi-fd` use case with enough real fds
  CAM_ULOGM_ASSERT((realfdCnt == 1) ||
                   (realfdCnt == SceneUtil::sensorHdrExposureAmount(scenario_)),
    "invalid real fds count for multi-exposure situation, "
    "buffd(%d/%d/%d) for nodeId(%d=%s)"  JOB_PRI " PipeJob{ %s}",
    fds[0], fds[1], fds[2], nodeId, StringProvider::toString(nodeId).c_str(),
    JOB_NUM(job.getJobId()), toFdInfo().c_str());
}

/**
 * Reset sensor sub-device when incorrect image size or no image is
 * received from sensor.
 * ESD is one of the case that make sensor output incorrect image
 * size.
 *
 * @param[in] streamOnImmediate: true for streamOn sensor immediately
 * after sensor reset; otherwise the sensor will keep in streamOff state.
 */
void SensorPipe::resetSensor(bool streamOnImmediate) {
  struct v4l2_ext_control ext_ctrl;
  ext_ctrl.id = V4L2_CID_MTK_SENSOR_RESET;
  ext_ctrl.value = streamOnImmediate;

  pipemgr_->setControl(sensorToSeninf_.first, &ext_ctrl, -1);
  return;
}

/**
 * StreamOn/StreamOff sensor sub-device after reseting.
 * Note that this method only work if the sensor sub-device have been reset.
 *
 * @param[in] streamOn: true for streamOn; otherwise streamOff.
 */
void SensorPipe::resetSensorStreamControl(bool streamOn) {
  struct v4l2_ext_control ext_ctrl;
  ext_ctrl.id = V4L2_CID_MTK_SENSOR_RESET_S_STREAM;
  ext_ctrl.value = streamOn;

  pipemgr_->setControl(sensorToSeninf_.first, &ext_ctrl, -1);
  return;
}

void SensorPipe::handleEsdRecovery() {
  // ESD recovery only happen at streamOn state
  {
    std::lock_guard<std::mutex> _l(stateLock_);
    if (state_ == SensorPipe::State::STREAM_OFF ||
        state_ == SensorPipe::State::STREAM_OFF_WITH_FRAME ||
        state_ == SensorPipe::State::STREAM_OFF_IN_PROGRESS) {
      LOGW("Sensor(%d) ESD happened after streamOff, recovery flow skipped",
            sensorId_);
      return;
    } else {
      isHandlingEsdRecovery_.store(true, std::memory_order_release);
      LOGD("Sensor(%d) ESD recovery +", sensorId_);
    }
  }

  /* please implementation ESD recovery here */
  // - use SensorPipe::resetSensor for sensor reset
  // - use SensorPipe::resetSensorStreamControl for sensor streamOn after reset

  /* please place the following snippet in-between ESD recovery flow
     and use the bounded pipestream instance to reset the viewfinder under
     external ISP mode */
  auto pipeStream = getBoundPipeStream(CHANNEL_ID_IMG0);
  CAM_ULOGM_ASSERT(pipeStream,
                  "invalid pipeStream of SensorPipe(%d) channelId(%d), "
                  "please check it",
                   sensorId_, CHANNEL_ID_IMG0);
  if ((pipeStream->getPipelineSchema() & PipelineSchema::EXTERNAL_ISP) ==
       PipelineSchema::EXTERNAL_ISP)
    pipeStream->resetViewfinder();

  isHandlingEsdRecovery_.store(false, std::memory_order_release);
  std::unique_lock<std::mutex> _l(esdRecoveryLock_);
  esdRecoveryCv_.notify_one();
  LOGD("Sensor(%d) ESD recovery -", sensorId_);
}

void SensorPipe::onEsdOccur() {
  /* please notify IspEngineWrapper of ESD event here */
  return;
}

/**
 * Enqueue a buffer
 *
 * @param[in] job: buffer descriptor for a frame which can include multiple
 *                  DMA information
 * @param[in] license: RequestLicense this frame binds to
 * @return status code: EPipeMgr::NO_ERROR(0) means normal, < 0 means error
 */
int32_t SensorPipe::enque(SensorPipeJob& job,
                          std::unique_ptr<IRequestLicense>&& license) {
  CAM_TRACE_NAME_FMT(CAM_TRACE_ENABLED(), "%s%s reqFd(%d) job(%d|%d)",
    sensorPipePrefix_.c_str(), __FUNCTION__, license->getFD(),
    JOB_NUM_TOP_HALF(job.jobId_), JOB_NUM_BOTTOM_HALF(job.jobId_));

  int32_t status = NSCam::toLiteral(EPipeMgr::NO_ERROR);
  auto nodeIdList = UNLIKELY(pipemgr_->mLogdEn) ?
      std::optional<std::stringstream>{""} : std::nullopt;
  auto bufInfo = UNLIKELY(pipemgr_->mLogdEn) ?
      std::optional<std::stringstream>{""} : std::nullopt;
  const char* engineName = nullptr;
  const auto needReset = resetBufferIdxCache_.load(std::memory_order_acquire);
  const bool hasConfig = validFd_.load(std::memory_order_acquire) != -1;
  AutoReleaser scopeRel(license, pipemgr_->requestLicenseMgr_);

  {
    std::unique_lock lk0(enqueueOpLock_, std::defer_lock);
    std::shared_lock lk1(pipeStreamLock_, std::defer_lock);
    std::shared_lock lk2(slavePipeStreamsLock_, std::defer_lock);
    std::lock(lk0, lk1, lk2);

    auto pipeStream = getBoundPipeStreamLocked(CHANNEL_ID_IMG0);
    if (UNLIKELY(!pipeStream)) {
      LOGE("sensorId(%d) no pipestream or switch to another sensor", sensorId_);
      return NSCam::toLiteral(EPipeMgr::NO_OPERATION);
    }

    const auto mainEngine = pipeStream->getEngine();
    const auto mainEngType = pipeStream->getEngineType();
    if (UNLIKELY(pipeStream->getAvailableEnqueId() != sensorId_ &&
                 mainEngType == EngineType::RAW)) {
      LOGE("sensorPipe(%d) try to enque " JOB_PRI " to pipeStream(%s), "
           "which is not matched with pipestream's availableEnqueId(%d)",
           sensorId_, JOB_NUM(job.getJobId()), mainEngine->getName(),
           pipeStream->getAvailableEnqueId());
      return NSCam::toLiteral(EPipeMgr::NO_OPERATION);
    }

    if (UNLIKELY(isLastEnqueRaised_.load(std::memory_order_acquire))) {
      LOGE("sensorPipe(%d) has been called signalLastEnqueDone(), but still "
           "try to enque " JOB_PRI " to pipeStream(%s)",
           sensorId_, JOB_NUM(job.getJobId()), mainEngine->getName());
      return NSCam::toLiteral(EPipeMgr::NO_OPERATION);
    }

    if (mainEngType == EngineType::RAW) {
      checkConfigurationInfo(*pipeStream, license->getFD(), job);
      checkValidSceneParamCombination(job);
    }

    engineName = mainEngine->getName();

    const int32_t request_fd = license ?  license->getFD() : -1;

    int32_t sensorCtrlRequestFd = request_fd;
    job.sensorId_ = sensorId_;

    if (state_ != SensorPipe::State::STREAM_ON &&
        state_ != SensorPipe::State::STREAM_ON_WITH_FRAME)
      sensorCtrlRequestFd = -1;

    job.front_end_data.sensor_setting.req_id = job.jobId_;
    // sensor control bounded with requestFd should not happen under ODT
    if (!SceneUtil::isODT(scenario_)) {
      setSensorControlInternal(job.front_end_data.sensor_setting,
                               sensorCtrlRequestFd);
      // set frame sync control
      if (job.frameSync_ != FrameSyncSwitch::NO_CTRL)
        setFrameSyncCtrl(job.frameSync_, request_fd);
    }
    {
      SensorControl control;

      control.id = V4L2_CID_MTK_CAM_SYNC_ID;
      control.value = job.syncId_;
      control.request_fd = request_fd;

      if (mainEngType == EngineType::RAW) {
        status = pipemgr_->setControl(mainEngine, control, false, false);
        if (UNLIKELY(status != NSCam::toLiteral(EPipeMgr::NO_ERROR)))
          return status;
      }

      auto flash_setting = &job.front_end_data.flash_setting;
      // Only allow disable config from the user in continous mode
      if (flash_setting->enable ||
          flash_setting->mode == V4L2_MTK_CAM_TG_FLASH_MODE_CONTINUOUS) {
        status = setTgFlash(flash_setting, request_fd);
        if (UNLIKELY(status != (int32_t)EPipeMgr::NO_ERROR))
          LOGE("sensorId(%d) setTgFlash failed.", sensorId_);
      }

      // set CAMSYS hardware data path
      if (mainEngType == EngineType::RAW)
        pipemgr_->setRawPath(mainEngine, job.port_selector, request_fd);
    }

    // NOTE: Reset index-mapping should not frequently happen
    if (UNLIKELY(needReset)) {
      pipeStream->cleanBufferPoolCache(needReset);
      for (auto& [ch, ps] : slavePipeStreams_)
        ps->cleanBufferPoolCache(needReset);
      resetBufferIdxCache_.store(0, std::memory_order_release);
      if (bufInfo)
        *bufInfo << "Reset:0x" << std::hex << needReset << " " << std::dec;
    }

    // parse and enque all node info from job
    int enque_node_cnt = 0;

    int multiExposureDataHandleCnt = 0, batchDataHandleCnt = 0;
    bool multiExposureNode = false, batchNode = false;
    BufFdArray multiexp_fd {-1, -1, -1}, buffd {-1, -1, -1};
    uint32_t bufIdx = 0;

    /**
     * For multi-exposure/batch image node data,
     * same node data will be listed side by side.
     */
    for (DataInfo const& data : job.node_data) {
      status = NSCam::toLiteral(EPipeMgr::NO_ERROR);
      if (UNLIKELY(nodeIdList))
        *nodeIdList << " " << data.channelId << ":" << data.id;

      auto setFormatIfChanged = [&data, this](const auto& entity, bool force) {
        const auto imgBuf(data.img_buf);
        V4L2Format fmt;
        auto status = pipemgr_->getFormat(entity, fmt);
        if (LIKELY(status == NSCam::toLiteral(EPipeMgr::NO_ERROR))) {
          const auto imgBufFmt =
            pipemgr_->isBayerFormat(imgBuf->getImgFormat() << 2)
              ? (imgBuf->getImgFormat() << 2) + imgBuf->getColorArrangement()
              : imgBuf->getImgFormat();
          const uint32_t pixelFormat = pipemgr_->getPixelFormat(imgBufFmt);
          DLOGD("imageBuffer format(0x%x) colorArrangement(0x%x)",
                imgBuf->getImgFormat(), imgBuf->getColorArrangement());
          const auto imageSize = imgBuf->getImgSize();

          if (UNLIKELY(force || pixelFormat != fmt.PixelFormat() ||
              imageSize.w != fmt.Width() || imageSize.h != fmt.Height() ||
              imgBuf->getBufStridesInBytes(0) != fmt.BytesPerLine(0))) {
            LOGD_P("enque", "NodeId(%d=%s) change image format from %s to "
                "fourcc:%s wxh:%dx%d bpl:%zu imgBuf{ fmt:0x%x colorArr:0x%x }",
                data.id, StringProvider::toString(data.id).c_str(),
                fmt.Msg().c_str(), V4L2Format::toString(pixelFormat).c_str(),
                imageSize.w, imageSize.h, imgBuf->getBufStridesInBytes(0),
                imgBuf->getImgFormat(), imgBuf->getColorArrangement());
            fmt.SetPixelFormat(pixelFormat);
            fmt.SetWidth(imageSize.w);
            fmt.SetHeight(imageSize.h);
            fmt.SetBytesPerLine(imgBuf->getBufStridesInBytes(0), 0);
            pipemgr_->setFormat(entity, fmt);
          }
        } else {
          LOGE("get Fmt failed status(%d) buffer(0x%" PRIxPTR ")",
              status, reinterpret_cast<intptr_t>(imgBuf));
        }
      };

      auto pipeStream = getBoundPipeStreamLocked(data.channelId);
      CAM_ULOGM_ASSERT(pipeStream,
        "invalid pipeStream of channelId(%d), please check it", data.channelId);

      CAM_ULOGM_ASSERT(data.img_buf != nullptr || data.fd != -1,
        "invalid FD for nodeId(%s) in " JOB_PRI ,
        StringProvider::toString(data.id).c_str(), JOB_NUM(job.getJobId()));

      uint32_t batchBufferAmount =
        pipemgr_->getBatchBufferAmount(sensorId_, data.channelId);

      switch (data.id) {
        case NODE_ID_PURE_RAW:
        case NODE_ID_SVIMGO_1:
        case NODE_ID_SVIMGO_2: {
          auto mediaEntity = pipeStream->getStream(data.id);
          CAM_ULOGM_ASSERT(mediaEntity, "invalid media entity of node(%s), "
            "please check it", StringProvider::toString(data.id).c_str());
          if (UNLIKELY(nodeIdList))
            *nodeIdList << "{b:" << batchBufferAmount << "}";

          multiExposureNode = false;
          batchNode = false;

          const auto imageBuffer(data.img_buf);
          if (UNLIKELY(imageBuffer == nullptr))
            break;

          if (SceneUtil::isRGBW(scenario_)) {
            // RGBW (w/ or w/o vHDR) support batch buffer only
            multiExposureDataHandleCnt++;
            multiExposureNode = true;

            if (multiexp_fd[0] == -1)
              multiexp_fd[0] = imageBuffer->getFD(0);
            else
              CAM_ULOGM_ASSERT(multiexp_fd[0] == imageBuffer->getFD(0), "%s",
                getBatchFDFailedMsg(multiexp_fd[0], imageBuffer->getFD(0),
                                    "RGBW", job, data.id).c_str());
          } else if (SceneUtil::sensorHdrExposureAmount(scenario_) > 1) {
            // vHDR only case supports both batch buffer and multi-fd buffer
            multiExposureDataHandleCnt++;
            multiExposureNode = true;

            for (auto& ele : multiexp_fd) {
              if (ele == -1) {
                ele = imageBuffer->getFD(0);
                break;
              }
              if (ele == imageBuffer->getFD(0))
                break;
            }
            // allow vHDR-only scenario run-time changing formats
            if (multiExposureDataHandleCnt ==
                SceneUtil::sensorHdrExposureAmount(scenario_)) {
              setFormatIfChanged(mediaEntity, hasConfig);
            }
          } else if (batchBufferAmount > 1) {  // smvr case
            batchDataHandleCnt++;
            batchNode = true;

            if (buffd[0] == -1)
              buffd[0] = imageBuffer->getFD(0);
            else
              CAM_ULOGM_ASSERT(buffd[0] == imageBuffer->getFD(0), "%s",
                getBatchFDFailedMsg(buffd[0], imageBuffer->getFD(0),
                                    "SMVR", job, data.id).c_str());
          } else {
            setFormatIfChanged(mediaEntity, hasConfig);
          }
          break;
        }
        case NODE_ID_MAIN_STREAM: {   // no vHDR/SMVR/RGBW support for
          multiExposureNode = false;  // processed raw video node
          batchNode = false;
          auto mediaEntity = pipeStream->getStream(data.id);
          CAM_ULOGM_ASSERT(mediaEntity, "invalid media entity of node(%s), "
            "please check it", StringProvider::toString(data.id).c_str());
          if (data.img_buf) {
            setFormatIfChanged(mediaEntity, hasConfig);
          }
          break;
        }
        case NODE_ID_RAWI_2:
          multiExposureNode = false;
          if (UNLIKELY(data.img_buf == nullptr))
            break;

          if (SceneUtil::isODT(scenario_)) {
            if (SceneUtil::isRGBW(scenario_)) {
              multiExposureDataHandleCnt++;
              multiExposureNode = true;

              if (multiexp_fd[0] == -1)
                multiexp_fd[0] = data.img_buf->getFD(0);
              else
                CAM_ULOGM_ASSERT(multiexp_fd[0] == data.img_buf->getFD(0), "%s",
                  getBatchFDFailedMsg(multiexp_fd[0], data.img_buf->getFD(0),
                                      "RGBW", job, data.id).c_str());
            } else if (SceneUtil::sensorHdrExposureAmount(scenario_) > 1) {
              multiExposureDataHandleCnt++;
              multiExposureNode = true;

              for (auto& ele : multiexp_fd) {
                if (ele == -1) {
                  ele = data.img_buf->getFD(0);
                  break;
                }
                if (ele == data.img_buf->getFD(0))
                  break;
              }
            }
          }
          break;
        case NODE_ID_RZH1N2TO_1:
        case NODE_ID_RZH1N2TO_2:
        case NODE_ID_RZH1N2TO_3: {
          auto mediaEntity = pipeStream->getStream(data.id);
          CAM_ULOGM_ASSERT(mediaEntity, "invalid media entity of node(%s), "
            "please check it", StringProvider::toString(data.id).c_str());

          multiExposureNode = false;
          batchNode = false;

          // crop
          struct v4l2_selection crop;

          crop.r.left = data.crop_region.p.x;
          crop.r.top = data.crop_region.p.y;
          crop.r.width = data.crop_region.s.w;
          crop.r.height = data.crop_region.s.h;

          pipemgr_->setCrop(mediaEntity, crop);
          break;
        }
        case NODE_ID_YUVO_1:
        case NODE_ID_YUVO_2:
        case NODE_ID_YUVO_3:
        case NODE_ID_YUVO_4:
        case NODE_ID_YUVO_5:
        case NODE_ID_DRZS4NO_1:
        case NODE_ID_DRZS4NO_3:
        case NODE_ID_DRZB2NO_1: {
          auto mediaEntity = pipeStream->getStream(data.id);
          CAM_ULOGM_ASSERT(mediaEntity, "invalid media entity of node(%s), "
            "please check it", StringProvider::toString(data.id).c_str());

          multiExposureNode = false;
          batchNode = false;

          // smvr
          if (batchBufferAmount > 1) {
            batchDataHandleCnt++;
            batchNode = true;

            if (UNLIKELY(data.img_buf == nullptr))
              break;

            if (buffd[0] == -1)
              buffd[0] = data.img_buf->getFD(0);
          }

          // crop
          struct v4l2_selection crop;

          crop.r.left = data.crop_region.p.x;
          crop.r.top = data.crop_region.p.y;
          crop.r.width = data.crop_region.s.w;
          crop.r.height = data.crop_region.s.h;

          pipemgr_->setCrop(mediaEntity, crop);

          // set format
          if (data.id == NODE_ID_YUVO_1 || data.id == NODE_ID_YUVO_2 ||
              data.id == NODE_ID_YUVO_3 || data.id == NODE_ID_YUVO_4 ||
              data.id == NODE_ID_YUVO_5 || data.id == NODE_ID_DRZB2NO_1) {
            if (data.img_buf) {
              setFormatIfChanged(mediaEntity, hasConfig);
            }
          }
          break;
        }
        case NODE_ID_META_STATS_CFG:
        case NODE_ID_META_STATS_0:
        case NODE_ID_META_STATS_1:
        case NODE_ID_EXTMETA_STATS_0:
        case NODE_ID_EXTMETA_STATS_1:
        case NODE_ID_EXTMETA_STATS_2:
        case NODE_ID_SV_MAIN_STREAM:
        case NODE_ID_SV_EXT_STREAM:
        case NODE_ID_MRAW_META_STATS_CFG:
        case NODE_ID_MRAW_META_STATS_0:
          multiExposureNode = false;
          batchNode = false;
          break;
        default:
          LOGW("try to enque unsupported node:%d", data.id);
          status = -1;
          break;
      }
      if (UNLIKELY(nodeIdList && data.sync_cache != SYNC_CACHE_DEFAULT))
        *nodeIdList << "{sc:" << StringProvider::toString(data.sync_cache)
                    << "}";

      if (multiExposureNode) {
        if (multiExposureDataHandleCnt ==
            SceneUtil::sensorHdrExposureAmount(scenario_) *
              (SceneUtil::isRGBW(scenario_) ? 2 : 1)) {
          multiExposureDataHandleCnt = 0;
          verifyMultiExpFDs(multiexp_fd, job, data.id);

          if (status == (int32_t)EPipeMgr::NO_ERROR) {
            if (UNLIKELY(data.img_buf == nullptr))
              multiexp_fd[0] = data.fd;

            status = pipeStream->enque(request_fd, sensorId_, data.id,
                                    multiexp_fd, bufIdx, data.sync_cache);
            if (status == (int32_t)EPipeMgr::NO_ERROR) {
              enque_node_cnt++;
            } else {
              LOGE("enque fail");
              return status;
            }
            if (UNLIKELY(bufInfo))
              *bufInfo << data.id << "-" << bufIdx << "_" << multiexp_fd[0]
                       << "_" << multiexp_fd[1] << "_" << multiexp_fd[2] << " ";
            multiexp_fd.fill(-1);
          }
        }
      } else if (batchNode) {
        if (batchDataHandleCnt == batchBufferAmount) {
          if (UNLIKELY(buffd[0] > 0 && buffd[0] != data.img_buf->getFD(0))) {
            LOGE("batch node(%d) buffd(%d) img_buf fd(%d) not use same blob!",
                data.id, buffd[0], data.img_buf->getFD(0));
            return -1;
          }
          batchDataHandleCnt = 0;

          if (status == (int32_t)EPipeMgr::NO_ERROR) {
            if (UNLIKELY(data.img_buf == nullptr))
              buffd[0] = data.fd;

            status = pipeStream->enque(request_fd, sensorId_, data.id,
                                      buffd, bufIdx, data.sync_cache);

            if (status == (int32_t)EPipeMgr::NO_ERROR) {
              enque_node_cnt++;
            } else {
              LOGE("enque fail");
              return status;
            }
            if (UNLIKELY(bufInfo))
              *bufInfo << data.id << "-" << bufIdx << "_" << buffd[0] << " ";
            buffd[0] = -1;
          }
        }
      } else {
        if (status == (int32_t)EPipeMgr::NO_ERROR) {
          buffd[0] = data.img_buf ? data.img_buf->getFD(0) : data.fd;
          status = pipeStream->enque(request_fd, sensorId_, data.id,
                                    buffd, bufIdx, data.sync_cache);
          if (status == (int32_t)EPipeMgr::NO_ERROR) {
            enque_node_cnt++;
          } else {
            LOGE("enque fail");
            return status;
          }
          if (UNLIKELY(bufInfo))
            *bufInfo << data.id << "-" << bufIdx << "_" << buffd[0] << " ";
          buffd[0] = -1;
        }
      }
    }

    if (UNLIKELY(!enque_node_cnt)) {
      LOGE("No configured node buffer enqueued!");
      return -1;
    }

    if (request_fd > 0) {
      job.setRequestFd(request_fd);
      pipemgr_->requestLicenseMgr_->raiseRequestEnqueued(
          request_fd, RequestLicenseMgr::SOURCE_SENSOR | sensorId_);
    }

    if (UNLIKELY(dataDumping_.load(std::memory_order_acquire)
                 && pipemgr_->isEnableBufferDump(mainEngType))) {
      dumpJobQue_.add(job);
      if (job.regDumpData_) {
        std::unique_lock<std::mutex> _l(dataDumpMapLock_);
        auto& vData = *job.regDumpData_;
        vData.clear();
        dataDumpMap_.emplace(job.getJobId(), std::move(vData));
        std::stringstream msg;
        for (auto it = dataDumpMap_.begin(); it != dataDumpMap_.end(); it++) {
          msg << (uint32_t)it->first << "|" << it->second.size() << " ";
        }
        LOGD("dataDumpMap_ jobId|size: %s", msg.str().c_str());
      }
    }

    // keep this under protection of enqueueOpLock_
    pipeStream->incEnqueCount();

    pipemgr_->release(std::move(license), false, false);

    {
      std::lock_guard<std::mutex> _l(usedRequestFdsLock_);
      usedRequestFds_.emplace_back(job.getRequestFd());
    }

    {
      std::lock_guard<std::mutex> _l(stateLock_);
      if (state_ == SensorPipe::State::INIT ||
          state_ == SensorPipe::State::STREAM_OFF)
        state_ = SensorPipe::State::STREAM_OFF_WITH_FRAME;
      else if (state_ == SensorPipe::State::STREAM_ON)
        state_ = SensorPipe::State::STREAM_ON_WITH_FRAME;
    }

    // enque job to PipeStream for tracking
    pipeStream->registerJob(job);
  }

  if (UNLIKELY(isCheckInitSetting_.load(std::memory_order_acquire)))
    applyInitCheck(job.front_end_data.sensor_setting);

  LOGD("[%d]sensorId(%d)_m%02d " JOB_PRI " requestFd(%d)%s portSel(%u) "
       "fs(%s) nodeIds(%s ) {%s} SensorCtrl{%s} %s timeout:%dms "
       "BufInfo{ %s} %d", openId_.load(std::memory_order_relaxed),
       sensorId_, sensorModeInfo_.first.load(std::memory_order_relaxed),
       JOB_NUM(job.getJobId()), job.getRequestFd(),
       !pipemgr_->requestLicenseMgr_->isInInfoSet(job.getRequestFd()) ?
       "_released" : "", static_cast<uint32_t>(job.port_selector),
       StringProvider::toString(job.frameSync_).c_str(),
       nodeIdList ? nodeIdList->str().c_str() : "",
       StringProvider::toString(scenario_).c_str(),
       StringProvider::toString(job.front_end_data.sensor_setting).c_str(),
       engineName, job.timeoutMs, bufInfo ? bufInfo->str().c_str() : "",
       pipemgr_->fetchDummyBuffer(NODE_ID_PURE_RAW));

  return status;
}

/**
 * Dequeue a buffer
 *
 * Dequeue until a buffer returns then fill buffer info to job
 *
 * @param[in] job: a processed job descriptor with buffer fd
 * @return status code
 */
int32_t SensorPipe::deque([[maybe_unused]] SensorPipeJob& job) {
  return 0;
}

void SensorPipe::enqueDataDump(std::string& dumpFile,
                               int64_t jobId,
                               uint32_t sequence) {
  DataDumpJob dumpJob;
  int32_t pipeId = pipeStream_->getEngineId();
  std::string dumpFileNamePosfix;
  dumpJob.frameIdx_ = sequence;
  dumpJob.jobIdx_ = jobId;
  dumpFileNamePosfix = "_" + std::to_string(static_cast<int>(jobId)) + "_raw_" +
                       std::to_string(pipeId) + "_" +
                       std::to_string(dumpJob.frameIdx_);

  if (!dumpFile.empty()) {
    dumpJob.dumpFileName_ = dumpFile + dumpFileNamePosfix + "_p1.dump";
  } else {
    dumpJob.dumpFileName_ = "/data/vendor/raw/camsys_reg" + dumpFileNamePosfix +
                            "_" + std::string(streamonTimeString_);
  }

  dataDumpJobQue_.push_back(dumpJob);
  DLOGD("sensorId(%d) finish enqueue dump job(%" PRId64 ") "
        "frame(%" PRId64 ") name(%s)",
        sensorId_, dumpJob.jobIdx_,
        dumpJob.frameIdx_, dumpJob.dumpFileName_.c_str());
  std::unique_lock<std::mutex> _ddl(dataDumpLock_);
  dataDumpCv_.notify_one();
}

int32_t SensorPipe::dequeDataDump(SensorPipeJob& job) {
  std::unique_lock<std::mutex> _l(dataDumpMapLock_);
  auto search = dataDumpMap_.find(job.getJobId());
  if (search != dataDumpMap_.end()) {
    int32_t timer = 100;
    while (!dataDumpMapCv_.wait_for(_l, std::chrono::milliseconds(timer),
           [&]{return !search->second.empty() ||
                      !dataDumping_.load(std::memory_order_acquire);})) {
      std::stringstream msg;
      for (auto it = dataDumpMap_.begin(); it != dataDumpMap_.end(); it++) {
        msg << (uint32_t)it->first << "|" << it->second.size() << " ";
      }
      LOGW("sensorId(%d) jobId(%" PRId64 ") data dump trywait(%d)"
           " dataDumpMap_ jobId|size: %s",
           sensorId_, job.getJobId(), timer, msg.str().c_str());
    }
    if (!dataDumping_.load(std::memory_order_acquire)) {
      LOGW("SensorId(%d) jobId(%" PRId64 ") dump fail due to sensorPipe"
           " has stopped.", sensorId_, job.getJobId());
      return (int32_t)EPipeMgr::ERROR;
    }
    *job.regDumpData_ = std::move(search->second);
    dataDumpMap_.erase(search->first);
  } else {
    return (int32_t)EPipeMgr::ERROR;
  }
  return (int32_t)EPipeMgr::NO_ERROR;
}

std::string SensorPipe::toString(SensorPipe::State state) {
  switch (state) {
    case SensorPipe::State::INIT:
      return "INIT";
    case SensorPipe::State::STREAM_OFF:
      return "STREAM_OFF";
    case SensorPipe::State::STREAM_OFF_WITH_FRAME:
      return "STREAM_OFF_WITH_FRAME";
    case SensorPipe::State::STREAM_ON:
      return "STREAM_ON";
    case SensorPipe::State::STREAM_ON_WITH_FRAME:
      return "STREAM_ON_WITH_FRAME";
    default:
      return "unknown";
  }
}

int32_t SensorPipe::dumpStream(std::string& src, DataDumpJob& job) {
  std::ifstream input(src, std::ifstream::binary);
  std::ofstream output(job.dumpFileName_, std::ofstream::binary);

  DLOGD("input read(%ld) state:%d,%d,%d,%d,%d", input.gcount(), input.good(),
         input.bad(), input.fail(), input.eof(), input.is_open());

  {
    std::unique_lock<std::mutex> _l(dataDumpMapLock_);
    if (!dataDumpMap_.empty()) {
      auto binary2vector = [&](std::ifstream& file)
           -> std::vector<unsigned char> {
        file.ignore(std::numeric_limits<std::streamsize>::max());
        std::streamsize length = file.gcount();
        file.clear();   //  Since ignore will have set eof.
        file.seekg(0, std::ios_base::beg);
        std::vector<unsigned char> vData;
        vData.resize(length);
        file.read(reinterpret_cast<char*>(vData.data()), length);
        if (file.gcount() != length)
          LOGW("mismatch file size target(%zu) != read(%zu)",
               length, file.gcount());
        return vData;
      };
      auto search = dataDumpMap_.find(job.jobIdx_);
      if (search != dataDumpMap_.end()) {
        search->second = binary2vector(input);
        dataDumpMapCv_.notify_one();
      }
    }
  }

  input.clear();   //  Since ignore will have set eof.
  output << input.rdbuf();

  input.close();
  output.close();
  return 0;
}

void SensorPipe::startDataDumpLocked() {
  auto pipeStream = getBoundPipeStreamLocked(CHANNEL_ID_IMG0);
  if (UNLIKELY(!pipeStream)) {
    LOGE("sensorId(%d) no pipestream or switch to another sensor", sensorId_);
    return;
  }

  std::string dumpCtrlHandle = "/proc/mtk_cam_dbg/" +
                               std::to_string(pipeStream->getEngineId()) +
                               "/ctrl";
  std::string dumpOnCmd = "d:s";

  int openFd = ::open(dumpCtrlHandle.c_str(), O_RDWR, 0660);
  if (openFd < 0) {
    LOGW("sensorId(%d) open dump handler fail errno(%s)",
          sensorId_, strerror(errno));
    return;
  }
  FileDescriptor fd(openFd);

  // start dump system
  int ret = ::write(fd.get(), dumpOnCmd.data(), dumpOnCmd.length());
  if (ret < 0 && errno != 0)
    LOGD("sensorId(%d) switch data dump on errno(%s)",
          sensorId_, strerror(errno));
}

void SensorPipe::stopDataDump() {
  auto pipeStream = getBoundPipeStream(CHANNEL_ID_IMG0);
  if (UNLIKELY(!pipeStream)) {
    LOGE("sensorId(%d) no pipestream or switch to another sensor", sensorId_);
    return;
  }

  std::string dumpCtrlHandle = "/proc/mtk_cam_dbg/" +
                               std::to_string(pipeStream->getEngineId()) +
                               "/ctrl";
  std::string dumpOffCmd = "d:e";

  int openFd = ::open(dumpCtrlHandle.c_str(), O_RDWR, 0660);
  if (openFd < 0) {
    LOGW("sensorId(%d) open dump handler fail errno(%s)",
          sensorId_, strerror(errno));
    return;
  }
  FileDescriptor fd(openFd);

  // stop dump system
  int ret = ::write(fd.get(), dumpOffCmd.data(), dumpOffCmd.length());
  if (ret < 0 && errno != 0)
    LOGW("sensorId(%d) switch data dump off errno(%s)",
         sensorId_, strerror(errno));
}

void SensorPipe::dataDumpHandler() {
  LOGD("dataDumpHandler run: sensorId(%d) dump timemark:%s",
             sensorId_, pipemgr_->CurrentTimeUsec(streamonTimeString_));

  auto pipeStream = getBoundPipeStream(CHANNEL_ID_IMG0);
  if (UNLIKELY(!pipeStream)) {
    LOGE("sensorId(%d) no pipestream or switch to another sensor", sensorId_);
    return;
  }

  std::string dumpCtrlHandle = "/proc/mtk_cam_dbg/" +
                               std::to_string(pipeStream->getEngineId()) +
                               "/ctrl";
  std::string dumpDataHandle = "/proc/mtk_cam_dbg/" +
                               std::to_string(pipeStream->getEngineId()) +
                               "/data";
  std::string readStartCmdPrefix = "r:s:";
  std::string readStartCmd;
  std::string readEndCmdPrefix = "r:e:";
  std::string readEndCmd;
  std::string frameIdx;

  // start dump handler
  dataDumping_.store(true, std::memory_order_release);

  int openFd = ::open(dumpCtrlHandle.c_str(), O_RDWR, 0660);
  if (openFd < 0) {
    LOGW("sensorId(%d) open dump handler fail errno(%s)",
         sensorId_, strerror(errno));
    dataDumping_.store(false, std::memory_order_release);
    return;
  }
  FileDescriptor fd(openFd);

  while (dataDumping_.load(std::memory_order_acquire) &&
         (state_ == SensorPipe::State::STREAM_ON ||
          state_ == SensorPipe::State::STREAM_ON_WITH_FRAME)) {
    // keep pop up from data dump queue if any
    if (!dataDumpJobQue_.empty()) {
      // get a job
      DataDumpJob& dumpJob = dataDumpJobQue_.front();
      frameIdx = std::to_string(dumpJob.frameIdx_);
      readStartCmd = readStartCmdPrefix + frameIdx;
      readEndCmd = readEndCmdPrefix + frameIdx;
      // start read
      ::write(fd.get(), readStartCmd.data(), readStartCmd.length());
      if (errno == EINVAL) {
        LOGW("sensorId(%d) invalid data dump frameidx:%" PRId64 " errno:%s",
             sensorId_, dumpJob.frameIdx_, strerror(errno));
        ::write(fd.get(), readEndCmd.data(), readEndCmd.length());
        dataDumpJobQue_.pop_front();
        errno = 0;
        continue;
      }
      // write to dump file path
      dumpStream(dumpDataHandle, dumpJob);
      LOGD("sensorId(%d) finish dump job(%d) frame(%" PRId64 ") name(%s)",
            sensorId_, static_cast<int32_t>(dumpJob.jobIdx_),
            dumpJob.frameIdx_, dumpJob.dumpFileName_.c_str());

      // stop read
      ::write(fd.get(), readEndCmd.data(), readEndCmd.length());
      dataDumpJobQue_.pop_front();
    } else {
      std::unique_lock<std::mutex> _ddl(dataDumpLock_);
      dataDumpCv_.wait(_ddl,
        [&]{return !dataDumpJobQue_.empty() ||
                   !dataDumping_.load(std::memory_order_acquire);});
    }
  }

  stopDataDump();
  LOGD("dataDumpHandler stop: sensorId(%d)", sensorId_);

  if (!dataDumpJobQue_.empty())
    dataDumpJobQue_.clear();
}

/**
 * Try to recycle an used request fd if exists
 */
void SensorPipe::tryRecycleUsedRequestFd() {
  int32_t usedRequestFd = -1;

  {
    std::lock_guard<std::mutex> _l(usedRequestFdsLock_);
    // lazy recycling mechanism that miminizes the frame sync
    // performance impact caused by a shared request file descriptor
    // among SensorPipe instances
    const auto accumulatedUsedFds = usedRequestFds_.size();
    if (accumulatedUsedFds > SensorPipe::kMinimumUsedRequestRequestFds) {
      usedRequestFd = usedRequestFds_.front();
      usedRequestFds_.pop_front();
    }
  }

  if (usedRequestFd != -1)
    tryRecycle(usedRequestFd);
}

/**
 * Try to recycle unused request fd
 *
 * @param[in] requestFd: the request fd attpemting to recycle
 * @param[in] skipReinitRequest:
 * close request file descriptor if true; otherwise re-init it
 */
void SensorPipe::tryRecycle(int32_t requestFd, bool skipReinitRequest) {
  auto status = pipemgr_->recycle(requestFd, skipReinitRequest);
  if (LIKELY(status == EPipeMgr::NO_ERROR))
    return;

  switch (status) {
    case EPipeMgr::NO_OPERATION:
      LOGW("sensorId(%d) do nothing since requestFd(%d) is still held by user" \
           " or was recycled before", sensorId_, requestFd);
      break;
    default:
      if (skipReinitRequest) {
        LOGE("sensorId(%d) close requestFd(%d) failed", sensorId_, requestFd);
      } else {
        // close request file descriptor directly
        // if cannot recycle it for unknown error
        LOGW("sensorId(%d) recycle requestFd(%d) failed, close it directly",
          sensorId_, requestFd);
        tryRecycle(requestFd, true);
      }
  }
}

/**
 * Wait start of frame event
 *
 * @param[in] message: user cookie for stopping event waiting
 * @param[in] event: event meta information including frame sequence and
 * timestamp
 * @return true for success, false for timeout or error
 */
bool SensorPipe::waitSof(int64_t& message, SofEvent& event) {
  CAM_TRACE_NAME_FMT(CAM_TRACE_ENABLED(), "%s%s",
    sensorPipePrefix_.c_str(), __FUNCTION__);

  std::lock_guard<std::mutex> _l(lock_);

  eventSofCookie_ = message;
  eventWaiting_ = true;

  // wait for sof event arrival or stopping event waiting
  {
    std::unique_lock<std::mutex> _l(sofEventCondLock_);
    sofEventCond_.wait(_l,
      [&]{ return !sofEventList_.empty() || !eventWaiting_; });
  }

  {
    std::lock_guard<std::mutex> _l(sofEventListLock_);

    if (UNLIKELY(sofEventList_.empty()))
      return false;

    // fill SoF event
    event = sofEventList_.front();

    sofEventList_.pop_front();
  }

  LOGD("sensorId(%d) frame sync event(%u) sof(%u)",
       sensorId_, event.eventSequenceNum, event.sofSequenceNum);

  return true;
}

/**
 * Signal to abort SOF event waiting
 *
 * @param[in] message: user cookie to match with the waiting operation
 */
void SensorPipe::signalSof(int64_t const& message) {
  auto tag = sensorPipePrefix_ + __FUNCTION__;
  CAM_TRACE_NAME(tag.c_str());

  LOGD("sensorId(%d)", sensorId_);
  if (eventSofCookie_ == message) {
    eventWaiting_ = false;
    sofEventCond_.notify_one();
  }
}

/**
 * Wait frame request drained event
 *
 * @param[in] message: user cookie for stop event waiting
 * @return true for success, false for timeout or error
 */
bool SensorPipe::waitRequestDue(int64_t& message) {
  auto tag = sensorPipePrefix_ + __FUNCTION__;
  CAM_TRACE_NAME(tag.c_str());

  constexpr int64_t kOneSecondInMicro = 1 * 1000 * 1000;
  constexpr int64_t kTimeoutInMicro   = 0.5 * 1000 * 1000;
  struct timeval timeval;
  int64_t startTime = 0, endTime = 0, requestDrainedTimestamp = 0;

  eventDueCookie_ = message;
  eventWaiting_ = true;

  gettimeofday(&timeval, nullptr);
  startTime = timeval.tv_sec * kOneSecondInMicro + timeval.tv_usec;

  while (requestDrainedEventList_.empty() && eventWaiting_) {
    CAM_TRACE_NAME("PipeMgr.SP.waitRequestDrainedEvent");

    std::unique_lock<std::mutex> _l(requestDrainedEventCondLock_);
    requestDrainedEventCond_.wait(_l);

    CAM_TRACE_NAME("PipeMgr.SP.gettimeofday");

    gettimeofday(&timeval, nullptr);
    endTime = timeval.tv_sec * kOneSecondInMicro + timeval.tv_usec;

    if ((endTime - startTime) > kTimeoutInMicro)
      return false;
  }

  {
    std::lock_guard<std::mutex> _l(requestDrainedEventListLock_);

    if (UNLIKELY(requestDrainedEventList_.empty()))
      return false;

    LOGD("sensorId(%d) find req drain in que", sensorId_);
    // fill Request drained event
    requestDrainedTimestamp = requestDrainedEventList_.front();

    requestDrainedEventList_.pop_front();
  }

  LOGD("sensorId(%d) request drained event timestamp(%llu)",
       sensorId_, requestDrainedTimestamp);

  return true;
}

/**
 * Signal to abort request drained event waiting
 *
 * @param[in] message: user cookie for stop event waiting
 */
void SensorPipe::signalRequestDue(int64_t const& message) {
  auto tag = sensorPipePrefix_ + __FUNCTION__;
  CAM_TRACE_NAME(tag.c_str());

  if (eventDueCookie_ == message)
    eventWaiting_ = false;
  requestDrainedEventCond_.notify_one();
}

/**
 * Core input size query function
 *
 * CAC table needs input size after
 * BIN/FRZ that means camsys core input.
 *
 * The query function can only be called after config
 * is done where sensor size and BIN/FRZ is set.
 *
 * It is kept in the middle of config done right after
 * camsys resource is managed then can be queried later
 * on.
 *
 * @param[out] width: core input width, fill 0 if not yet configured
 * @param[out] height: core input height, fill 0 if not yet configured
 * @return NO_ERROR or others for error cases
 */
int32_t SensorPipe::queryCoreInputSize(uint32_t& width, uint32_t& height) {
  int32_t status = (int32_t)EPipeMgr::NO_ERROR;

  NSCam::MSize coreInputSize;

  auto it = pipemgr_->coreInputSizePool_.find(sensorId_);
  if (it != pipemgr_->coreInputSizePool_.end()) {
    coreInputSize = it->second;
    width = coreInputSize.w;
    height = coreInputSize.h;
    return status;
  }

  width = 0;
  height = 0;
  return status;
}

/**
 * Pixel mode query function
 *
 * For checking current camsys running pixel mode.
 *
 * @param[out] pixelMode: underlying pixel mode
 * @return NO_ERROR or others for error cases
 */
int32_t SensorPipe::queryPixelMode(uint32_t& pixelMode) {
  int32_t status = (int32_t)EPipeMgr::NO_ERROR;

  pixelMode = 1;

  return status;
}

uint32_t SensorPipe::queryExtMetaSize(uint32_t scenario) const {
  std::shared_ptr<V4L2Device> baseDevice;
  sensorToSeninf_.first->getDevice(baseDevice);
  const V4L2Subdevice* subDevice =
      reinterpret_cast<const V4L2Subdevice*>(baseDevice.get());
  if (UNLIKELY(!subDevice)) {
    LOGE("sensorId(%d) invalid subDevice, do nothing", sensorId_);
    return 0;
  }

  // query sensor's ext meta size
  uint32_t extMetaSize = subDevice->GetExtMetaSize(scenario);

  LOGD("sensorId(%d) scenario(%u) extMetaSizse(%u)",
    sensorId_, scenario, extMetaSize);

  return extMetaSize;
}

/**
 * Query PDAF block information from sensor for size calculation
 *
 * The main purpose is to calculate the max required size of pd table
 * and pd points
 *
 * @param[in] sensorId: the sensor Id of pipe
 * @param[out] pdi: the pdi max size of specidied sensor
 * @param[out] pdo: the pdo max size of specidied sensor
 * @return: status message
 */
int32_t SensorPipe::queryPDESize(uint32_t& pdi, uint32_t& pdo) const {
  CAM_TRACE_CALL();

  std::shared_ptr<V4L2Device> baseDevice;
  sensorToSeninf_.first->getDevice(baseDevice);
  V4L2Subdevice* subDevice = reinterpret_cast<V4L2Subdevice*>(baseDevice.get());
  if (UNLIKELY(!subDevice)) {
    LOGE("sensorId(%d) invalid subDevice, do nothing", sensorId_);
    return 0;
  }

  struct SET_PD_BLOCK_INFO_T pdblk;
  int32_t status = subDevice->GetPDAFInformation(pdblk, 0);
  if (status != NSCam::toLiteral(EPipeMgr::NO_ERROR)) {
    LOGE("sensorId(%d) getPDAFInformation failed(%d)", sensorId_, status);
    return status;
  }

  // denominator can not be 0
  if (pdblk.i4SubBlkW == 0 || pdblk.i4SubBlkH == 0)
    return status;

  pdo = (((pdblk.i4PitchX / pdblk.i4SubBlkW) * 2 * 2) * pdblk.i4BlockNumX + 32)
        * (((pdblk.i4PitchY / pdblk.i4SubBlkH) * 3) * pdblk.i4BlockNumY);

  pdi = ((8 + ((pdblk.i4PitchX / pdblk.i4SubBlkW) * 2 * 2))
        * ((pdblk.i4PitchY / pdblk.i4SubBlkH) * 3)) * pdblk.i4BlockNumY;

  LOGD("sensor(%d) pdo(%d) pdi(%d)", sensorId_, pdo, pdi);

  return status;
}

std::tuple<uint32_t, uint32_t> SensorPipe::queryFrameLengthInfo() const {
  std::shared_ptr<V4L2Device> baseDevice;
  sensorToSeninf_.first->getDevice(baseDevice);
  const V4L2Subdevice* subDevice =
      reinterpret_cast<const V4L2Subdevice*>(baseDevice.get());
  if (UNLIKELY(!subDevice)) {
    LOGE("sensorId(%d) invalid subDevice, return {1, 1}", sensorId_);
    return {1, 1};
  }

  return subDevice->GetFrameLengthInfo();
}

std::unique_ptr<IRequestLicense> SensorPipe::acquire() {
  return pipemgr_->acquire();
}

std::unique_ptr<IRequestLicense> SensorPipe::duplicate(int32_t availableFd) {
  return pipemgr_->duplicate(availableFd);
}

void SensorPipe::release(std::unique_ptr<IRequestLicense>&& reqLicense,
                         bool synchronous, bool verbose) {
  pipemgr_->release(std::move(reqLicense), synchronous, verbose);
}

void SensorPipe::setBoundPipeStream(
    ChannelId channelId,
    std::shared_ptr<PipeStream> boundPipeStream) {
  if (channelId == CHANNEL_ID_IMG0) {
    std::lock_guard<std::shared_mutex> _l(pipeStreamLock_);
    setBoundPipeStreamLocked(channelId, boundPipeStream);
    return;
  }

  std::lock_guard<std::shared_mutex> _l(slavePipeStreamsLock_);
  setBoundPipeStreamLocked(channelId, boundPipeStream);
}

void SensorPipe::setBoundPipeStreamLocked(
    ChannelId channelId,
    std::shared_ptr<PipeStream> boundPipeStream) {
  // which is connected to 'CHANNEL_ID_IMG0' would be main pipeStream
  if (channelId == CHANNEL_ID_IMG0) {
    pipeStream_ = boundPipeStream;
    return;
  }

  // modify or insert the slave PipeStream instance
  slavePipeStreams_[channelId] = boundPipeStream;
}

std::shared_ptr<PipeStream> SensorPipe::getBoundPipeStream(
    ChannelId channelId) {
  std::shared_lock<std::shared_mutex> _l(
    channelId == CHANNEL_ID_IMG0 ? pipeStreamLock_ : slavePipeStreamsLock_);
  return getBoundPipeStreamLocked(channelId);
}

std::shared_ptr<PipeStream> SensorPipe::getBoundPipeStreamLocked(
    ChannelId channelId) {
  // return the master PipeStream instance if the channel ID is CHANNEL_ID_IMG0
  if (channelId == CHANNEL_ID_IMG0)
    return pipeStream_;

  // otherwise, return the slave PipeStream instance if exists
  auto it = slavePipeStreams_.find(channelId);
  if (it != slavePipeStreams_.end())
    return it->second;

  return nullptr;
}

SharedMediaEntity SensorPipe::getSensor() const {
  // sensorToSeninf_ is set by ctor called on PipeMgr::init().
  // Therefore, it is safe to skip this lock.
  // std::lock_guard<std::mutex> _l(sensorToSeninfLock_);
  return sensorToSeninf_.first;
}

SharedMediaEntity SensorPipe::getSensorInterface() const {
  // sensorToSeninf_ is set by ctor called on PipeMgr::init().
  // Therefore, it is safe to skip this lock.
  // std::lock_guard<std::mutex> _l(sensorToSeninfLock_);
  return sensorToSeninf_.second;
}

void SensorPipe::checkLicenseInQue() {
  auto pipeStream = getBoundPipeStream(CHANNEL_ID_IMG0);
  if (LIKELY(pipeStream)) {
    if (UNLIKELY(!pipeStream->isAllLicenseRelease())) {
      pipeStream->dumpJobQueue();
      pipemgr_->requestLicenseMgr_->dump();
      auto tb = CAM_ULOG_TIMEBOMB_VERBOSE_CREATE(
        __ULOG_MODULE_ID, "CamDeliver:RELEASE_AFTER_HW_OFF", 1, 1, 10000,
        "invalid request file descriptor release order. "
        "sensorId(%d) has enqued buffers, but requestFd "
        "NOT YET RELEASED before SensorPipe::stop", sensorId_);
      int cnt = 0;
      do {
        ::sleep(10000);
        LOGW("waiting for ulog to commit suicide");
      } while (++cnt < 100);  // block this thread long enough
    }
  }
  pipemgr_->requestLicenseMgr_->clearTracking(
      RequestLicenseMgr::SOURCE_SENSOR | sensorId_);
}

void SensorPipe::checkValidSceneParamCombination(
  const SensorPipeJob& job) const {
  // Check item 1: Mstream mode should use 60 fps
  // NOTE: Mstream ODT don't care since sensor is not attached to camsys
  const bool isMstream2Exp = SceneUtil::isMstream2ExpNotODT(scenario_);
  const bool is60FPS = job.front_end_data.sensor_setting.frame_rate == 600;
  if (UNLIKELY(isMstream2Exp && !is60FPS)) {
    LOGE_P("enque", "Invalid SceneParam Combination: Wrong FPS(%d/10) under "
           "Mstream-2Exp", job.front_end_data.sensor_setting.frame_rate);
    LOGE_P("enque", "sensorId(%d) " JOB_PRI " {%s} SensorCtrl{%s}",
         sensorId_, JOB_NUM(job.getJobId()),
         StringProvider::toString(scenario_).c_str(),
         StringProvider::toString(job.front_end_data.sensor_setting).c_str());
    auto tb = CAM_ULOG_TIMEBOMB_VERBOSE_CREATE(
      __ULOG_MODULE_ID, "P1Node", 1, 1, 10000,
      "sensorId(%d) get FPS(%d/10) under Mstream-2Exp", sensorId_,
      job.front_end_data.sensor_setting.frame_rate);
    int cnt = 0;
    do {
      ::sleep(10000);
      LOGW("waiting for ulog to commit suicide");
    } while (++cnt < 100);  // block this thread long enough
  }

  // Check item 2: exposure count from AE and scene should be the same
  // NOTE: bypass checking when 3A exposure count is zero or non-VHDR scene
  const bool sceneNeedCheck =
    SceneUtil::isNormalScene(scenario_) || SceneUtil::isMstreamScene(scenario_);
  const auto& sensorSetting(job.front_end_data.sensor_setting);
  if (sensorSetting.exposure.cnt != 0 && sceneNeedCheck) {
    // DCG sensor merge is a special case that AE will provide 2 as exp_cnt
    const int32_t scenExpCnt = SceneUtil::isDCGSensorMerge(scenario_)
        ? 2
        : SceneUtil::sensorHdrExposureAmount(scenario_);
    if (UNLIKELY(sensorSetting.exposure.cnt != scenExpCnt)) {
      LOGE_P("enque", "Invalid SceneParam Combination: Get different ExpCnt. "
             "from AE(%d) / from Scene(%d)",
             sensorSetting.exposure.cnt, scenExpCnt);
      LOGE_P("enque", "sensorId(%d) " JOB_PRI " {%s} SensorCtrl{%s}",
           sensorId_, JOB_NUM(job.getJobId()),
           StringProvider::toString(scenario_).c_str(),
           StringProvider::toString(sensorSetting).c_str());
      auto tb = CAM_ULOG_TIMEBOMB_VERBOSE_CREATE(
        __ULOG_MODULE_ID, "P1Node", 1, 1, 10000,
        "sensorId(%d) get differet ExpCnt. from AE(%d) / from Scene(%d)",
        sensorId_, sensorSetting.exposure.cnt, scenExpCnt);
      int cnt = 0;
      do {
        ::sleep(10000);
        LOGW("waiting for ulog to commit suicide");
      } while (++cnt < 100);  // block this thread long enough
    }
  }

  // Check item 3: buffer count (IMGO/RAWI) should align with scene descriptions
  // NOTE: check vHDR/RGBW currently
  if (sceneNeedCheck) {
    int32_t imgoCnt = 0, rawiCnt = 0;                        // overall count
    int32_t imgoConsecutiveCnt = 0, rawiConsecutiveCnt = 0;  // consecutive cnt
    for (const auto& data : job.node_data) {
      if (data.id == NODE_ID_PURE_RAW)
         ++imgoCnt;
      else if (imgoCnt != 0 && imgoConsecutiveCnt == 0)
        imgoConsecutiveCnt = imgoCnt;
    }
    if (imgoConsecutiveCnt == 0)
      imgoConsecutiveCnt = imgoCnt;
    if (UNLIKELY(SceneUtil::isODT(scenario_))) {
      for (const auto& data : job.node_data) {
        if (data.id == NODE_ID_RAWI_2)
           ++rawiCnt;
        else if (rawiCnt != 0 && rawiConsecutiveCnt == 0)
          rawiConsecutiveCnt = rawiCnt;
      }
      if (rawiConsecutiveCnt == 0)
        rawiConsecutiveCnt = rawiCnt;
    }

    const int32_t exposureAmount =
        SceneUtil::sensorHdrExposureAmount(scenario_) *
        (SceneUtil::isRGBW(scenario_) ? 2 : 1);

    bool passCheck = true;
    if (imgoCnt != 0)
      passCheck &= (imgoCnt == exposureAmount) &&
                   (imgoConsecutiveCnt == exposureAmount);
    if (rawiCnt != 0)
      passCheck &= (rawiCnt == exposureAmount) &&
                   (rawiConsecutiveCnt == exposureAmount);

    if (UNLIKELY(!passCheck)) {
      std::string str;
      for (const auto& data : job.node_data)
        str = str + " " + std::to_string(data.channelId) + ":"
            + std::to_string(data.id);

      LOGE_P("enque", "Mismatch Buffer Amount with SceneParam. sensorId(%d) "
             JOB_PRI " {%s} expected(%d or 0) vs imgoCnt(%d) rawiCnt(%d)"
             "imgoConsecutiveCnt(%d) rawiConsecutiveCnt(%d) nodeIds(%s )",
             sensorId_, JOB_NUM(job.getJobId()),
             StringProvider::toString(scenario_).c_str(), exposureAmount,
             imgoCnt, rawiCnt, imgoConsecutiveCnt, rawiConsecutiveCnt,
             str.c_str());
      auto tb = CAM_ULOG_TIMEBOMB_VERBOSE_CREATE(
        __ULOG_MODULE_ID, "P1Node", 1, 1, 10000,
        "Mismatch Buffer Amount with SceneParam. sensorId(%d) " JOB_PRI
        " {%s} expected(%d or 0) vs imgoCnt(%d) rawiCnt(%d)"
        "imgoConsecutiveCnt(%d) rawiConsecutiveCnt(%d) nodeIds(%s )",
        sensorId_, JOB_NUM(job.getJobId()),
        StringProvider::toString(scenario_).c_str(), exposureAmount,
        imgoCnt, rawiCnt, imgoConsecutiveCnt, rawiConsecutiveCnt, str.c_str());
      int cnt = 0;
      do {
        ::sleep(10000);
        LOGW("waiting for ulog to commit suicide");
      } while (++cnt < 100);  // block this thread long enoug
    }
  }
}

/**
 * Sensor's static information query function
 *
 * @param[in] sensorScenario: a sensor scenario ID that
 * is prefixed by SENSOR_SCENARIO_ID_.
 * @param[out] status: NO_ERROR or others for error cases
 * @return sensor's static information (FPS, vertical blanking,
 * horizontal blanking and pixel rate for sensorScenario.
 */
struct mtk_sensor_static_param SensorPipe::getSensorStaticInformation(
    uint32_t sensorScenario,
    int32_t& status) const {
  //
  if (pipemgr_->sensorStaticInfo_.count(sensorId_) &&
      pipemgr_->sensorStaticInfo_.at(sensorId_).count(sensorScenario)) {
    DLOGD("sensorId(%u) sensorMode(%u) use preloaded sensor_static_param",
         sensorId_, sensorScenario);
    status = NSCam::toLiteral(EPipeMgr::NO_ERROR);
    return pipemgr_->sensorStaticInfo_.at(sensorId_).at(sensorScenario);
  }

  struct mtk_sensor_static_param staticParam;
  staticParam.scenario_id = sensorScenario;

  struct v4l2_ext_control ext_ctrl;
  ext_ctrl.id = V4L2_CID_MTK_SENSOR_STATIC_PARAM;
  ext_ctrl.size = sizeof(mtk_sensor_static_param);
  ext_ctrl.ptr = &staticParam;

  status = pipemgr_->tryControl(sensorToSeninf_.first, &ext_ctrl);

  pipemgr_->sensorStaticInfo_[sensorId_][sensorScenario] = staticParam;

  return staticParam;
}

std::vector<uint32_t> SensorPipe::getSeamlessSensorScenarios(
    uint32_t sensorScenario,
    int32_t& status) const {
  std::vector<uint32_t> seamlessScenarios;

  std::shared_ptr<V4L2Device> baseDevice;
  sensorToSeninf_.first->getDevice(baseDevice);
  const V4L2Subdevice* subDevice =
      reinterpret_cast<const V4L2Subdevice*>(baseDevice.get());
  if (UNLIKELY(!subDevice)) {
    LOGE("sensorId(%d) invalid subDevice, do nothing", sensorId_);
    status = NSCam::toLiteral(EPipeMgr::NO_OPERATION);
    return seamlessScenarios;
  }

  status = subDevice->GetSeamlessSensorScenarios(
    sensorScenario, seamlessScenarios);
  if (status != NSCam::toLiteral(EPipeMgr::NO_ERROR)) {
    LOGE("sensorId(%d) failed(%d)", sensorId_, status);
    seamlessScenarios.clear();
  }

  return seamlessScenarios;
}

struct mtk_stagger_info SensorPipe::getStaggerInfo(
    uint32_t sensorScenario,
    int32_t& status) const {
  struct mtk_stagger_info staggerInfo {
    .scenario_id = sensorScenario };

  struct v4l2_ext_control ext_ctrl {
    .id = V4L2_CID_MTK_STAGGER_INFO,
    .size = sizeof(staggerInfo),
    .ptr = &staggerInfo, };

  status = pipemgr_->tryControl(sensorToSeninf_.first, &ext_ctrl);

  return staggerInfo;
}

void SensorPipe::setScenario(const struct mtk_cam_scen& scen) {
  std::lock_guard<std::mutex> _l(scenLock_);
  scenario_ = scen;
}

const struct mtk_cam_scen& SensorPipe::getScenario() {
  std::lock_guard<std::mutex> _l(scenLock_);
  return scenario_;
}

void SensorPipe::checkConfigurationInfo(
  PipeStream& pipeStream, const int32_t requestFd, const SensorPipeJob& job) {
  // Check item 1: requestFd for configuration and enque() should be the same
  const auto spFd = validFd_.load(std::memory_order_acquire);
  const auto psFd = pipeStream.getValidFd();
  if (spFd != -1 || psFd != -1) {  // configuration happens before
    CAM_ULOGM_ASSERT((spFd == requestFd) && (psFd == requestFd),
      "RequestFd(%d) for enque() is different from requestFd for configure() "
      "(ConfigFd for sensorPipe(%d):%d ConfigFd for pipeStream(%s):%d).",
      requestFd, sensorId_, spFd, pipeStream.getEngine()->getName(), psFd);
    // reset back to -1
    validFd_.store(-1, std::memory_order_release);
    pipeStream.setValidFd(-1);
  }

  // Check item 2: valid sensorMode switch control
  // Note: ODT don't care since sensor is not attached to camsys
  const auto& sensorSetting(job.front_end_data.sensor_setting);
  const auto& enqMode = sensorSetting.sensor_scenario;
  const auto cfgMode = sensorModeInfo_.second.load(std::memory_order_acquire);
  if (enqMode != -1 || cfgMode != -1) {  // attempt to seamless switch
    if (!SceneUtil::isODT(scenario_)) {
      const bool enqCfgModeMismatch = (enqMode != cfgMode);
      bool outsideSeamlessGroup = false;
      {
        std::lock_guard _l(seamlessGroupLock_);
        outsideSeamlessGroup =
            std::find(seamlessGroup_.cbegin(), seamlessGroup_.cend(),
                      enqMode) == seamlessGroup_.cend();
      }

      if (UNLIKELY(enqCfgModeMismatch || outsideSeamlessGroup)) {
        std::string debugInfo;
        {
          std::lock_guard _l(seamlessGroupLock_);
          for (const auto& mode : seamlessGroup_)
            debugInfo = debugInfo + std::to_string(mode) + " ";
        }
        CAM_ULOGM_ASSERT(false, "Attempt to switch sensor mode but %s. "
          "sensorId(%d) requestFd(%d)" JOB_PRI " SensorCtrl{%s}. "
          "SensorMode-CFG(%d)-ENQ(%d) seamlessGroup{ %s}",
          enqCfgModeMismatch
            ? "receiving mismatch sensor mode from configure and enqueue"
            : "new sensor mode is not in seamless group",
          sensorId_, requestFd, JOB_NUM(job.getJobId()),
          StringProvider::toString(sensorSetting).c_str(),
          cfgMode, enqMode, debugInfo.c_str());
      }
    }
    // update / reset sensor mode info
    sensorModeInfo_.first.store(enqMode, std::memory_order_release);
    sensorModeInfo_.second.store(-1, std::memory_order_release);
  }
}

/**
 * Reset Buffer Index mapping
 *
 * @param[in] nodeIds: a bitfield represents a list of nodeIds that user
 *                     want to reset buffer index mapping
 */
void SensorPipe::cleanBufferCache(uint64_t nodeIds) {
  static_assert((NodeId::NODE_ID_MAX - NODE_ID_UNKNOWN) <= 64,
    "the maximum value of NODE_ID_MAX - NODE_ID_UNKNOWN exceed 64");
  auto toStr = [](uint64_t nodeIds) {
    std::string s(" ");
    for (int i = NODE_ID_UNKNOWN; i < NODE_ID_MAX; ++i)
      if (nodeIds & (1UL << i))
        s = s + std::to_string(i) + " ";
    return s;
  };
  resetBufferIdxCache_.store(nodeIds, std::memory_order_release);
  LOGD("sensorId(%d) receives command to reset buffer index mapping for "
       "following nodeIds list {%s}.",
       sensorId_, toStr(nodeIds).c_str());
}

void SensorPipe::queryTimestamp(uint64_t& boottime, uint64_t& monotime,
                                uint64_t*& pTimestamp, DataInfo& data,
                                const uint64_t timestamp) {
  if (SceneUtil::isODT(scenario_)) {
    /* mono time from meta cfg input, boot time from other output */
    /* fill both type of timestamp the same with existed one */
    if (data.id == NODE_ID_META_STATS_CFG ||
      data.id == NODE_ID_MRAW_META_STATS_CFG) {
      data.timestamp_mono = timestamp;
      monotime = timestamp;
      data.timestamp_boot = data.timestamp_mono;
    } else {
      data.timestamp_boot = timestamp;
      boottime = timestamp;
      data.timestamp_mono = data.timestamp_boot;
    }
  } else {
    // frame header timestamp order: mono timestamp -> boot timestamp
    if (data.id == NODE_ID_META_STATS_0 && data.img_buf != nullptr) {
      pTimestamp = reinterpret_cast<uint64_t *>(
        reinterpret_cast<struct mtk_cam_uapi_meta_raw_stats_0*>(
        data.img_buf->getBufVA(0))->timestamp.timestamp_buf);

      data.timestamp_mono = pTimestamp[0];
      monotime = pTimestamp[0];
      data.timestamp_boot = pTimestamp[1];
      boottime = pTimestamp[1];
      DLOGD("boot(%" PRIu64 ") mono(%" PRIu64 ")", boottime, monotime);
    } else if (data.id == NODE_ID_EXTMETA_STATS_0 ||
               data.id == NODE_ID_META_STATS_1) {
      // NOTE:
      // 1. NODE_ID_META_STATS_0 provides
      //    external ISP processed RAW timestamp
      // 2. NODE_ID_EXTMETA_STATS_0 provides sensor sof timestamp
      data.timestamp_boot = timestamp;
      data.timestamp_mono = data.timestamp_boot;
    }
  }
}

bool SensorPipe::PipeJobQue::get(int64_t reqJobId,
                                 SensorPipeJob& reqJob,
                                 bool first) {
  std::lock_guard<std::mutex> _l(queLock_);

  if (que_.empty()) {
    LOGW("sensorId(%d) There is no in-flight job in PipeJobQue, do nothing",
         reqJob.sensorId_);
    return false;
  }

  bool found = false;

  if (first) {  // get the first job
    reqJob = que_.front();
    found = true;
  } else {  // otherwise, get the job matching reqJobId
    for (auto&& job : que_) {
      if (job.getJobId() == reqJobId) {
        reqJob = job;
        found = true;
        break;
      }
    }
  }

  if (found) {
    DLOGD("sensorId(%d) PipeJobQue ReqJobId(%d)",
      reqJob.sensorId_, static_cast<int32_t>(reqJob.getJobId()));
  } else {
    LOGW("sensorId(%d) cannot find ReqJobId(%d) in PipeJobQue",
         reqJob.sensorId_, static_cast<int32_t>(reqJob.getJobId()));
  }

  return true;
}

void SensorPipe::PipeJobQue::add(SensorPipeJob const& reqJob) {
  std::lock_guard<std::mutex> _l(queLock_);
  LOGV("PipeJobQue add ReqJobId(%d)", static_cast<int32_t>(reqJob.getJobId()));
  que_.push_back(reqJob);
}

void SensorPipe::PipeJobQue::addFront(SensorPipeJob const& reqJob) {
  std::lock_guard<std::mutex> _l(queLock_);
  LOGV("PipeJobQue addFront ReqJobId(%d)",
    static_cast<int32_t>(reqJob.getJobId()));
  que_.push_front(reqJob);
}

void SensorPipe::PipeJobQue::del(int64_t reqJobId) {
  std::lock_guard<std::mutex> _l(queLock_);
  LOGV("PipeJobQue del ReqJobId(%d)", static_cast<int32_t>(reqJobId));
  for (auto it = que_.begin(); it != que_.end(); it++) {
    if (it->getJobId() == reqJobId) {
      que_.erase(it);
      break;
    }
  }
}

int32_t SensorPipe::PipeJobQue::size() {
  std::lock_guard<std::mutex> _l(queLock_);
  return que_.size();
}

SensorPipe::EventAvailableListenerImpl::EventAvailableListenerImpl(
  SensorPipe& parent)
  : parent_(parent) {}

void SensorPipe::EventAvailableListenerImpl::onFrameSync(
  const SofEvent& event) {
  std::lock_guard<std::mutex> _l(parent_.userListenerLock_);
  if (LIKELY(parent_.userListener_)) {
    CAM_TRACE_NAME_FMT(CAM_TRACE_ENABLED(), "%s fsync",
      parent_.sensorPipePrefix_.c_str());
    parent_.userListener_->onFrameSync(event);
  } else {  // TO BE REMOVED
    {
      std::lock_guard<std::mutex> _l(parent_.sofEventListLock_);
      parent_.sofEventList_.push_back(event);
    }

    parent_.sofEventCond_.notify_one();
  }
}

void SensorPipe::EventAvailableListenerImpl::onRequestDrained(
  uint64_t timestamp) {
  std::lock_guard<std::mutex> _l(parent_.userListenerLock_);
  if (LIKELY(parent_.userListener_)) {
    CAM_TRACE_NAME_FMT(CAM_TRACE_ENABLED(), "%s req_drained",
      parent_.sensorPipePrefix_.c_str());
    parent_.userListener_->onRequestDrained();
  } else {  // TO BE REMOVED
    {
      std::lock_guard<std::mutex> _l(parent_.requestDrainedEventListLock_);
      parent_.requestDrainedEventList_.push_back(timestamp);
    }

    parent_.requestDrainedEventCond_.notify_one();
  }
}

void SensorPipe::EventAvailableListenerImpl::onEndOfStream() {
  // TODO(MTK): check if can remove state transition
  // after event thread refactoring
  std::lock_guard<std::mutex> _l(parent_.stateLock_);
  if (parent_.state_ == SensorPipe::State::STREAM_ON ||
      parent_.state_ == SensorPipe::State::STREAM_ON_WITH_FRAME) {
    parent_.state_ = SensorPipe::State::STREAM_OFF;
  }
}

void SensorPipe::EventAvailableListenerImpl::onEsdRecovery() {
  parent_.onEsdOccur();
}

void SensorPipe::EventAvailableListenerImpl::onSensorTriggered(
  const mtk_cam_event_sensor_trigger& event) {
  std::lock_guard<std::mutex> _l(parent_.extIspListenerLock_);
  if (parent_.extIspListener_)
    parent_.extIspListener_->onSensorTriggered(event);
}

void SensorPipe::EventAvailableListenerImpl::onExtIspCamsysReady() {
  std::lock_guard<std::mutex> _l(parent_.extIspListenerLock_);
  if (parent_.extIspListener_)
    parent_.extIspListener_->onExtIspCamsysReady();
}

void SensorPipe::EventAvailableListenerImpl::onRequestDumped(
  const v4l2_event_frame_sync& frameSync) {
  CAM_TRACE_NAME("req_dumped");

  SensorPipeJob job;
  bool gotJob = parent_.dumpJobQue_.get(0, job, true);

  if (gotJob) {
    LOGD("sensorId(%d) V4L2_EVENT_REQUEST_DUMPED, " \
         "jobId(%d) frame_seq(%u)",
         parent_.sensorId_, static_cast<int32_t>(job.getJobId()),
         frameSync.frame_sequence);
    parent_.enqueDataDump(job.regDumpName_, job.getJobId(),
                  frameSync.frame_sequence);
    parent_.dumpJobQue_.del(job.getJobId());
  } else {
    LOGW("sensorId(%d) receive V4L2_EVENT_REQUEST_DUMPED "
         "but fail to get job.", parent_.sensorId_);
  }
}

void SensorPipe::setExternalIspEventListener(
  std::unique_ptr<ExternalIspEventListener>&& listener) {
  std::lock_guard<std::mutex> _l(extIspListenerLock_);

  LOGD("sensorId(%d) set extIspListener(0x%" PRIxPTR ")",
    sensorId_, reinterpret_cast<intptr_t>(listener.get()));

  extIspListener_ = std::move(listener);
}

void SensorPipe::DequeListenerImpl::deque(
  std::vector<AvailableNode>& availableNodes) {
  SensorPipeJob job;
  auto pipeStream = parent_.getBoundPipeStream(CHANNEL_ID_IMG0);
  if (UNLIKELY(!pipeStream)) {
    LOGW("sensorId(%d) no pipestream or switch to another sensor",
         parent_.sensorId_);
    return;
  }

  auto nodeIdList = UNLIKELY(parent_.pipemgr_->mLogdEn) ?
    std::optional<std::stringstream>{""} : std::nullopt;

  // consider available nodes cross job
  while (!availableNodes.empty()) {
    // 1. update SensorPipeJob
    // get job from main pipestream job queue
    pipeStream->getInflightJob(parent_.sensorId_, availableNodes, job);
    job.pollCounts++;

    if (UNLIKELY(nodeIdList)) {
      nodeIdList->str("");
      nodeIdList->clear();
    }

    // query frame header timestamp for base timestamp
    uint64_t boottime = 0;
    uint64_t monotime = 0;
    uint64_t *pTimestamp = nullptr;
    bool jobFail = false;
    // update data info from availableNodes to Job
    for (auto it = availableNodes.begin(); it != availableNodes.end();) {
      // maybe job have same node data, erase available node after
      // update node data
      bool needErased = false;
      for (auto& data : job.node_data) {
        if (data.id == it->nodeId_ && data.channelId == it->chId_ &&
            data.frame_done == BufferState::FRAME_UNDONE) {
          parent_.queryTimestamp(boottime, monotime, pTimestamp, data,
             it->timestamp_);
          data.frame_done = it->bad_ ?
             FRAME_DONE_ERROR : FRAME_DONE_NO_ERROR;
          needErased = true;
          data.pollRound = job.pollCounts;

          // job fail if one of videonodes has deq fail
          jobFail |= it->deqStatus_ < NSCam::toLiteral(EPipeMgr::NO_ERROR) ?
                    true : false;
        }
      }
      if (needErased)
        it = availableNodes.erase(it);
      else
        ++it;
    }

    // 2. update timestamp in SensorPipeJob
    auto belongToSMVR = [](NodeId nodeId) {
      return nodeId == NODE_ID_PURE_RAW ||
              nodeId == NODE_ID_YUVO_1 ||
              nodeId == NODE_ID_YUVO_2 ||
              nodeId == NODE_ID_YUVO_3 ||
              nodeId == NODE_ID_YUVO_4 ||
              nodeId == NODE_ID_YUVO_5 ||
              nodeId == NODE_ID_DRZS4NO_1 ||
              nodeId == NODE_ID_DRZS4NO_3 ||
              nodeId == NODE_ID_DRZB2NO_1;
    };

    std::vector<uint64_t> batchBoottime;
    std::vector<uint64_t> batchMonotime;
    uint32_t batchBufferAmount = 0;
    // In SMVR, every batch node have same buffer number
    for (auto& data : job.node_data) {
      if (belongToSMVR(data.id))
        batchBufferAmount = parent_.pipemgr_->getBatchBufferAmount(
          parent_.sensorId_, data.channelId);
    }
    const bool isBatchModeWithTimestamp = parent_.batchTimeEn_ &&
                                          batchBufferAmount;
    if (isBatchModeWithTimestamp && pTimestamp) {
      for (int i = 0; i < batchBufferAmount; ++i) {
        auto timestampBase(pTimestamp + i*2);
        if (monotime > 0) {
          batchMonotime.push_back(timestampBase[0]);
          DLOGD("mono frameTime(%" PRIu64 ")", timestampBase[0]);
        }
        if (boottime > 0) {
          batchBoottime.push_back(timestampBase[1]);
          DLOGD("boot frameTime(%" PRIu64")", timestampBase[1]);
        }
      }
    }

    uint32_t timeAssignCnt = 0;
    bool jobDone = true;
    for (auto& data : job.node_data) {
      bool isBatchNode = isBatchModeWithTimestamp && belongToSMVR(data.id);
      DLOGD("data.id(%d) boottime(%" PRIu64 ", %s) monotime(%" PRIu64", %s)"
            " done(%s)", data.id,
            boottime, boottime > parent_.lastFrameBoottime_ ? "OK" : "NG",
            monotime, monotime > parent_.lastFrameMonotime_ ? "OK" : "NG",
            StringProvider::toString(data.frame_done).c_str());

      if (isBatchNode && !batchBoottime.empty() && !batchMonotime.empty()) {
        if (boottime > 0)
          data.timestamp_boot = batchBoottime[timeAssignCnt];
        if (monotime > 0)
          data.timestamp_mono = batchMonotime[timeAssignCnt];
        timeAssignCnt = (timeAssignCnt + 1) % batchBufferAmount;
      } else {
        if (boottime > 0)
          data.timestamp_boot = boottime;
        if (monotime > 0)
          data.timestamp_mono = monotime;
      }

      jobDone &=
        (data.frame_done == BufferState::FRAME_UNDONE ? false : true);

      if (UNLIKELY(nodeIdList)) {
        *nodeIdList << " " << data.channelId << ":" << data.id
                    << "(" << StringProvider::toString(data.frame_done)
                    << ")";
        if (data.pollRound != 0)
          *nodeIdList << ":" << data.pollRound;
      }
    }
    if (boottime > 0)
      parent_.lastFrameBoottime_ = boottime;
    if (monotime > 0)
      parent_.lastFrameMonotime_ = monotime;

    if (jobDone || jobFail) {
      job.job_state = jobDone ? JobState::JOB_DONE : JobState::JOB_ERR;

      // fill in hdrTimeStamp if running in stagger/mstream on afo done
      if (SceneUtil::isHdrScene(parent_.scenario_)) {
        struct mtk_cam_hdr_timestamp_info timestamp = {};
        pipeStream->getHDRtimestampinfo(timestamp);
        job.hdrTimeStamp = ISPVersionAdaptor::toMW(timestamp);
      }

      {
        std::lock_guard<std::mutex> _m(parent_.drainLock_);
        pipeStream->deregisterJob(job);
      }
      parent_.drainCv_.notify_one();

      if (UNLIKELY(parent_.dataDumping_.load(std::memory_order_acquire) &&
                   job.regDumpData_ && jobDone &&
        parent_.pipemgr_->isEnableBufferDump(pipeStream->getEngineType()))) {
        if (parent_.dequeDataDump(job) !=
            NSCam::toLiteral(EPipeMgr::NO_ERROR)) {
          LOGW("sensorId(%d) " JOB_PRI " cannot get data dump",
          parent_.sensorId_, JOB_NUM(job.getJobId()));
        }
      }

      // get HW debug status
      if (parent_.isEnableHWDebug_) {
        struct v4l2_ext_control ext_ctrl = {};
        ext_ctrl.id = V4L2_CID_GET_CSI2_IRQ_STATUS;

        auto seninf = parent_.getSensorInterface();
        CAM_ULOGM_ASSERT(seninf, "sensorId(%d) fail to get seninf media entity",
                         parent_.sensorId_);
        parent_.pipemgr_->getControl(seninf, &ext_ctrl);
        job.hwDebugStatus = ext_ctrl.value;
      }
    } else {
      auto status = pipeStream->updateInflightJob(job);
      if (status < NSCam::toLiteral(EPipeMgr::NO_ERROR))
        pipeStream->dumpJobQueue();
    }

    if (jobDone || jobFail || DynamicLog::level() > 0) {
      LOGD("sensorId(%d) " JOB_PRI " requestFd(%d) state(%s) poll(%d) "
           "hwDebugStatus(0x%x) nodeIds(%s )%s",
        parent_.sensorId_, JOB_NUM(job.getJobId()), job.getRequestFd(),
        StringProvider::toString(job.job_state).c_str(), job.pollCounts,
        job.hwDebugStatus, nodeIdList ? nodeIdList->str().c_str() : "",
        SceneUtil::isHdrScene(parent_.scenario_) ?
        StringProvider::toString(
        ISPVersionAdaptor::toISP(job.hdrTimeStamp)).c_str() : "");
    }

    {
      std::lock_guard<std::mutex> _l(parent_.jobListenerLock_);
      CAM_TRACE_NAME_FMT(CAM_TRACE_ENABLED(), "%s%s job(%d|%d) %s",
        parent_.sensorPipePrefix_.c_str(), __FUNCTION__,
        JOB_NUM_TOP_HALF(job.jobId_), JOB_NUM_BOTTOM_HALF(job.jobId_),
        jobDone ? "DONE" : jobFail ? "ERR" : "");
      if (LIKELY(parent_.jobListener_))
        parent_.jobListener_->deque(job);
    }

    if (jobDone || jobFail)
      parent_.tryRecycleUsedRequestFd();
  }
}

SensorPipe::EventHandlerImpl::EventHandlerImpl(SensorPipe& parent)
  : parent_(parent) {}

void SensorPipe::EventHandlerImpl::handleEsdRecovery() {
  parent_.handleEsdRecovery();
}

void SensorPipe::setIsEnableHWDebug(const bool isEnableHWDebug) {
  if (UNLIKELY(isEnableHWDebug))
    LOGW("SensorId(%d) enable HW debug.", sensorId_);

  isEnableHWDebug_ = isEnableHWDebug;
}

void SensorPipe::DequeListenerImpl::dropAll() {
  auto pipeStream = parent_.getBoundPipeStream(CHANNEL_ID_IMG0);
  if (UNLIKELY(!pipeStream)) {
    LOGW("sensorId(%d) no pipestream or switch to another sensor",
         parent_.sensorId_);
    return;
  }
  while (pipeStream->hasFrontJob(parent_.sensorId_)) {
    auto[job, hasFrontJob] = pipeStream->frontJob(parent_.sensorId_);

    CAM_TRACE_STR_BEGIN(CAM_TRACE_ENABLED(),
      (parent_.sensorPipePrefix_ + __FUNCTION__ +
       " job(" + std::to_string(JOB_NUM_TOP_HALF(job.jobId_)) +
       "|" + std::to_string(JOB_NUM_BOTTOM_HALF(job.jobId_)) + ")").c_str());

    job.job_state = JobState::JOB_ERR;

    parent_.tryRecycleUsedRequestFd();

    {
      std::lock_guard<std::mutex> _m(parent_.drainLock_);
      pipeStream->deregisterJob(job);
    }
    parent_.drainCv_.notify_one();

    LOGD("sensorId(%d) " JOB_PRI " requestFd(%d) state(%s)",
        parent_.sensorId_, JOB_NUM(job.getJobId()), job.getRequestFd(),
        StringProvider::toString(job.job_state).c_str());

    {
      std::lock_guard<std::mutex> _l(parent_.jobListenerLock_);
      if (LIKELY(parent_.jobListener_))
        parent_.jobListener_->deque(job);
    }
    CAM_TRACE_STR_END();
  }
}

}  // namespace isp7
}  // namespace pipemgr
}  // namespace camsys
}  // namespace NSCam
