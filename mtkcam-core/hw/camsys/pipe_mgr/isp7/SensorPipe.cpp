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

#include <imgsensor-user_vnd.h>
#include <video/mtk_camera-v4l2-controls.h>
#include <video/mtk_camera-videodev2.h>

#include <internal/mtkcam-core/hw/camsys/pipe_mgr/isp7/PipeMgr.h>
#include <internal/mtkcam-core/hw/camsys/pipe_mgr/isp7/PipeStream.h>
#include <internal/mtkcam-core/hw/camsys/pipe_mgr/isp7/RequestLicenseMgr.h>
#include <internal/mtkcam-core/hw/camsys/pipe_mgr/isp7/SensorPipe.h>
#include <internal/mtkcam-core/hw/camsys/pipe_mgr/isp7/StringProvider.h>
#include <internal/mtkcam-core/hw/camsys/pipe_mgr/utils/Log.h>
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
#include <map>
#include <memory>
#include <sstream>
#include <string>
#include <tuple>
#include <utility>
#include <vector>
#include <chrono>

#include "mc/MediaEntity.h"  // TODO(MTK): define mc header library

CAM_ULOG_DECLARE_MODULE_ID(MOD_PIPEMGR_BASIC)

namespace NSCam {
namespace camsys {
namespace pipemgr {
namespace isp7 {

using ::NSCam::external::ExternalIspEventListener;
using ::NSCam::utils::sys::FileDescriptor;

SensorPipe::SensorPipe(isp7::SensorId sensorId,
                       SensorToSensorInterfacePair sensorToSeninf,
                       std::shared_ptr<PipeMgr> pipeMgr)
    : sensorId_(sensorId),
      sensorPipePrefix_("PipeMgr.SP(" + std::to_string(sensorId_) + ")."),
      sensorToSeninf_(sensorToSeninf),
      pipemgr_(pipeMgr),
      state_(SensorPipe::State::INIT) {}

SensorPipe::SensorPipe(SensorPipe&& sensorPipe)
    : sensorId_(sensorPipe.sensorId_),
      sensorPipePrefix_("PipeMgr.SP(" + std::to_string(sensorId_) + ")."),
      sensorToSeninf_(sensorPipe.sensorToSeninf_),
      pipemgr_(std::move(sensorPipe.pipemgr_)),
      state_(SensorPipe::State::INIT) {}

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

  int32_t status = static_cast<int32_t>(EPipeMgr::NO_ERROR);
  const auto seninf = getSensorInterface();

  SensorControl control = {
      .id = V4L2_CID_MTK_SENINF_S_STREAM,
      .value = 1,
  };

  status = pipemgr_->setControl(seninf, control, false, true, true);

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

  int32_t status = static_cast<int32_t>(EPipeMgr::NO_ERROR);
  const auto seninf = getSensorInterface();

  SensorControl control = {
      .id = V4L2_CID_MTK_SENINF_S_STREAM,
      .value = 0,
  };

  status = pipemgr_->setControl(seninf, control, false, true, true);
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

    if (UNLIKELY(pipemgr_->mIsBufferDumpEnable))
      startDataDumpLocked();

    status = pipemgr_->start(sensorId_, CHANNEL_ID_IMG0);
    for (auto& [channelId, pipestream] : slavePipeStreams_)
      status = pipemgr_->start(sensorId_, channelId);

    if (pipemgr_->isSlowMotion(sensorId_) && pipemgr_->isBatchTimeEnable())
      batchTimeEn_ = true;
    else
      batchTimeEn_ = false;

    // keep evtListener for notifying events
    {
      std::lock_guard<std::mutex> _l(userListenerLock_);
      userListener_ = listener;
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

      if (pipemgr_->mIsBufferDumpEnable) {
        dataDumpThread_ = std::thread([this]() { dataDumpHandler(); });
        LOGD("sensorId(%d) dump timemark:%s",
             sensorId_, pipemgr_->CurrentTimeUsec(streamonTimeString_));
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
  CAM_TRACE_NAME(!CAM_TRACE_ENABLED()? "" :
    (sensorPipePrefix_ + __FUNCTION__ + "(" +
     StringProvider::toString(StopOption(opt)) + ")").c_str());

  // wait for ESD recovery
  std::lock_guard<std::mutex> _l(esdRecoveryLock_);

  bool hasPipeStream = true;
  auto pipeStream = getBoundPipeStream(CHANNEL_ID_IMG0);
  if (UNLIKELY(!pipeStream)) {
    LOGW("sensorId(%d) no pipestream or switch to another sensor", sensorId_);
    hasPipeStream = false;
  }

  // check RequestLicense before we call all videoNode's stop
  checkLicenseInQue();

  int32_t status = NSCam::toLiteral(EPipeMgr::NO_ERROR);

  if (LIKELY(hasPipeStream)) {
    /* stream off all video nodes */
    status = pipemgr_->stop(
      sensorId_, CHANNEL_ID_IMG0, SP_STREAM_OFF, opt);
    {
      std::lock_guard<std::mutex> _l(slavePipeStreamsLock_);
      for (auto& [channelId, pipestream] : slavePipeStreams_)
        status = pipemgr_->stop(sensorId_, channelId, SP_STREAM_OFF, opt);
    }

    /* unbind all pipestreams */
    status = pipemgr_->stop(sensorId_, CHANNEL_ID_IMG0, SP_UNBIND, opt);
    {
      std::lock_guard<std::mutex> _l(slavePipeStreamsLock_);
      for (auto& [channelId, pipestream] : slavePipeStreams_)
        status = pipemgr_->stop(sensorId_, channelId, SP_UNBIND, opt);
    }

    pipeStream->removeEventAvailableListener();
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

  // TODO(MTK): should we return here if not sastifying the state transition?
  {
    CAM_TRACE_NAME("waitStateLock");
    std::lock_guard<std::mutex> _l(stateLock_);
    if (state_ == SensorPipe::State::STREAM_ON ||
        state_ == SensorPipe::State::STREAM_ON_WITH_FRAME) {
      state_ = SensorPipe::State::STREAM_OFF;
    }

    dataDumping_ = false;

    dequeueCv_.notify_one();
    dataDumpCv_.notify_one();

    /* clean job queue */
    LOGD("sensorId(%d) clean job start, hasPipeStream(%d) stopOption(%s)",
          sensorId_, hasPipeStream,
          StringProvider::toString(StopOption(opt)).c_str());

    if (LIKELY(hasPipeStream) &&
        pipeStream->getEngineType() == EngineType::RAW) {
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
  CAM_TRACE_NAME(!CAM_TRACE_ENABLED()? "" :
      (sensorPipePrefix_ + __FUNCTION__).c_str());

  std::lock_guard<std::mutex> _l(sensorControlLock_);

  int32_t status = (int32_t)EPipeMgr::NO_ERROR;
  int32_t request_fd = requestFd;
  uint32_t exp_cnt = setting.exposure.cnt;

  if (state_ != SensorPipe::State::STREAM_ON &&
      state_ != SensorPipe::State::STREAM_ON_WITH_FRAME)
    request_fd = -1;

  auto pipeStream = getBoundPipeStreamLocked(CHANNEL_ID_IMG0);
  auto fus_only = setting.fus_only;
  if (exp_cnt > 0) {
    status =
        pipemgr_->setExposure(sensorId_, *pipeStream_,
                              setting, fus_only, request_fd);
    if (status != (int32_t)EPipeMgr::NO_ERROR)
      return status;
  } else {
    auto& exposureAmount(pipemgr_->sensorCapableExposureNum_[sensorId_]);

    if (pipemgr_->isHdrSensor(sensorId_) &&
        pipemgr_->hdrFusionChange(sensorId_, fus_only))
      pipemgr_->switchHdrFeature(sensorId_, *pipeStream, exposureAmount,
                                 fus_only, request_fd);
    else if (pipemgr_->isMstream(sensorId_) &&
        pipemgr_->hdrFusionChange(sensorId_, fus_only))
      pipemgr_->switchMstreamFeature(sensorId_, *pipeStream, exposureAmount,
                                     fus_only, request_fd);
  }

  std::tuple<uint32_t, int64_t> controlTable[] = {
      {V4L2_CID_MTK_MAX_FPS, setting.frame_rate},
      {V4L2_CID_MTK_ANTI_FLICKER, setting.flicker_adjustment ? 1 : 0},
      {V4L2_CID_TEST_PATTERN, setting.test_pattern},
  };

  bool needTestPatternColor = false;
  for (auto& [scid, value] : controlTable) {
    // set control
    SensorControl control;
    control.id = scid;
    control.value = value;

    if (request_fd >= 0)
      control.request_fd = request_fd;

    switch (scid) {
      case V4L2_CID_TEST_PATTERN:
      case V4L2_CID_MTK_MAX_FPS:
      case V4L2_CID_MTK_ANTI_FLICKER: {
        if ((scid == V4L2_CID_MTK_MAX_FPS && value <= 0) ||
            (scid == V4L2_CID_TEST_PATTERN && value < 0))
          break;

        if (control.request_fd >= 0)
          status = pipemgr_->setControl(sensorToSeninf_.first, control, false,
                                        false);
        else
          status =
              pipemgr_->setControl(sensorToSeninf_.first, control, false, true);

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

  auto setSubdevControl = [&] (auto&& subdev, auto& ext_ctrl,
                              int32_t requestFd) {
    std::shared_ptr<V4L2Subdevice> subDevice;
    struct media_entity_desc entityDesc;
    subdev->getDevice((std::shared_ptr<V4L2Device>&)subDevice);
    subdev->getEntityDesc(entityDesc);
    CAM_ULOGM_ASSERT(subDevice, "Get subDevice fail!");
    DLOGD("sensorId(%d) ==%s :subDevice->SetControl== %s",
          sensorId_, entityDesc.name,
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
    if (status != NSCam::toLiteral(EPipeMgr::NO_ERROR)) {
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
    if (status != NSCam::toLiteral(EPipeMgr::NO_ERROR)) {
      LOGE("sensorId(%d) : SetControl :%s with awb gain failed error:%s",
           sensorId_, StringProvider::toString((CtrlId)ext_ctrl.id).c_str(),
           strerror(errno));
      return status;
    }
  }

  if (request_fd == -1 && pipemgr_->mLogdEn)
    LOGD("[Initial Setting] %s", StringProvider::toString(setting).c_str());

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
      if (pipeStream->hasFrontJob(sensorId_)) {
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

  dequeueCv_.notify_one();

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
 * The oldest registered EventAvailable listener is removed after
 * this invocation.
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

  pipeStream->removeEventAvailableListener();

  LOGD("remove event listener from sensorId(%d)", sensorId_);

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

  pipeStream->notifyFrontJob();

  LOGD("remove engine(%s) from sensorId(%d)",
    pipeStream->getEngine()->getName(), sensorId_);
  setBoundPipeStream(CHANNEL_ID_IMG0, nullptr);
  {
    std::lock_guard<std::mutex> _l(slavePipeStreamsLock_);
    for (auto& [channelId, pipestream] : slavePipeStreams_) {
      if (pipestream) {
        LOGD("remove engine(%s) from sensorId(%d)",
          pipestream->getEngine()->getName(), sensorId_);
        setBoundPipeStreamLocked(channelId, nullptr);
      }
    }
  }

  {
    std::lock_guard<std::mutex> _l(dequeueLock_);
    dequeueCv_.notify_one();
  }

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
    LOGE("sensorId(%d):%s: tg flash failed, %s",
         sensorId_,
         entityName.c_str(),
         strerror(errno));
  }

  return status;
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
  std::lock_guard<std::mutex> _l(esdRecoveryLock_);
  {
    std::lock_guard<std::mutex> _l(stateLock_);
    if (state_ == SensorPipe::State::STREAM_OFF ||
        state_ == SensorPipe::State::STREAM_OFF_WITH_FRAME) {
      LOGW("ESD happened after streamOff, recovery flow skipped");
      return;
    }
  }

  /* please implementation ESD recovery here */
  // - use SensorPipe::resetSensor for sensor reset
  // - use SensorPipe::resetSensorStreamControl for sensor streamOn after reset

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
  CAM_TRACE_NAME(!CAM_TRACE_ENABLED()? "" :
      (sensorPipePrefix_ + __FUNCTION__ + " req("
       + std::to_string(license->getFD()) + ") job("
       + std::to_string(job.jobId_) + ")").c_str());

  std::scoped_lock _lk(enqueueOpLock_, pipeStreamLock_, slavePipeStreamsLock_);

  auto pipeStream = getBoundPipeStreamLocked(CHANNEL_ID_IMG0);
  if (UNLIKELY(!pipeStream)) {
    LOGE("sensorId(%d) no pipestream or switch to another sensor", sensorId_);
    return NSCam::toLiteral(EPipeMgr::NO_OPERATION);
  }

  if (UNLIKELY(pipeStream->isSwitching()))
    LOGW("sensor(%d) pipestream(%s) is switching",
      sensorId_, pipeStream->getEngine()->getName());

  int32_t status = NSCam::toLiteral(EPipeMgr::NO_ERROR);
  const int32_t request_fd = license ?  license->getFD() : -1;

  int32_t sensorCtrlRequestFd = request_fd;
  const uint32_t exp_cnt = job.front_end_data.sensor_setting.exposure.cnt;

  auto nodeIdList = pipemgr_->mLogdEn ?
      std::optional<std::stringstream>{""} : std::nullopt;

  job.sensorId_ = sensorId_;

  if (state_ != SensorPipe::State::STREAM_ON &&
      state_ != SensorPipe::State::STREAM_ON_WITH_FRAME)
    sensorCtrlRequestFd = -1;

  auto isFusOnly = [&](const auto& job) {
    int mainStreamCnt = 0;
    bool result = false;

    for (DataInfo const& data : job.node_data) {
      switch (data.id) {
        case NODE_ID_MAIN_STREAM:
          mainStreamCnt++;
        break;
      }
    }

    /**
     * preprocess (hdr on next frame)
     * hdr or hdr 1-exp -> N-exp case (must have exp cnt)
     */
    int exp_cnt = job.front_end_data.sensor_setting.exposure.cnt;
    if (mainStreamCnt == 1 && exp_cnt > 1) {
      DLOGD("HDR raw fusion only mode:1, exp:%d", exp_cnt);
      return true;
    } else if (!(pipemgr_->isHdrSensor(sensorId_) ||
        pipemgr_->isMstream(sensorId_))) {
      return result;
    }

    /**
     * postprocess (already hdr)
     * hdr fusion only raw only apply on hdr + 1 imgo
     * may have no exposure setting
     */
    if (mainStreamCnt > 1) {
        result = false;
    } else {
      if (mainStreamCnt == 1) {
        DLOGD("HDR raw fusion only mode:1");
        return true;
      }

      // probe to keep raw fusion mode no change
      if (!pipemgr_->hdrFusionChange(sensorId_, true)) {
        DLOGD("keep HDR raw fusion only mode:1");
        return true;
      } else {
        DLOGD("keep HDR raw fusion only mode:0");
        return false;
      }
    }
    return result;
  };

  bool fus_only = isFusOnly(job);
  job.front_end_data.sensor_setting.fus_only = fus_only;
  job.front_end_data.sensor_setting.req_id = job.jobId_;
  setSensorControl(job.front_end_data.sensor_setting, sensorCtrlRequestFd);
  {
    SensorControl control;

    control.id = V4L2_CID_MTK_CAM_SYNC_ID;
    control.value = job.syncId_;
    control.request_fd = request_fd;

    if (pipeStream->getEngineType() == EngineType::RAW) {
        status =
            pipemgr_->setControl(pipeStream->getEngine(),
                                  control, false, false);

        if (status != NSCam::toLiteral(EPipeMgr::NO_ERROR))
          return status;
    }

    auto flash_setting = &job.front_end_data.flash_setting;

    // Only allow disable config from the user in continous mode
    if (flash_setting->enable ||
        flash_setting->mode == V4L2_MTK_CAM_TG_FLASH_MODE_CONTINUOUS) {
      status = setTgFlash(flash_setting, request_fd);
      if (status != (int32_t)EPipeMgr::NO_ERROR)
        DLOGD(
            "sensor:%d enable flash failed: "
            "en(%d),id(%d),mode(%d),pulse(%d),offset(%d),h_width(%d),l_width(%"
            "d)",
            sensorId_, flash_setting->enable, flash_setting->device_id,
            flash_setting->mode, flash_setting->pulse_number,
            flash_setting->offset, flash_setting->high_width,
            flash_setting->low_width);
    }

    // set CAMSYS hardware data path
    pipemgr_->setRawPath(pipeStream->getEngine(), job.port_selector,
                         request_fd);
    // set CAMSYS bin switch
    pipemgr_->setBinSwitch(pipeStream->getEngine(), job.binSwitch, request_fd);

    // set CAMSYS frame sync control
    if (job.frameSync_ != FrameSyncSwitch::NO_CTRL) {
      pipemgr_->setFrameSyncSwitch(pipeStream->getEngine(), job.frameSync_,
                                   request_fd);
    }
  }

  // parse and enque all node info from job
  int enque_node_cnt = 0;

  int multiExposureDataHandleCnt = 0;
  bool multiExposureNode = false;
  int batchDataHandleCnt = 0;
  bool batchNode = false;
  int buffd = 0;
  uint32_t _;

  /**
   * For multi-exposure/batch image node data,
   * same node data will be listed side by side.
   */
  for (DataInfo const& data : job.node_data) {
      status = NSCam::toLiteral(EPipeMgr::NO_ERROR);
      if (nodeIdList)
        *nodeIdList << " " << data.channelId << ":" << data.id;

      auto pipeStream = getBoundPipeStreamLocked(data.channelId);
      CAM_ULOGM_ASSERT(pipeStream,
                      "invalid pipeStream of channelId(%d), please check it",
                      data.channelId);

      uint32_t batchBufferAmount =
        pipemgr_->getBatchBufferAmount(sensorId_, data.channelId);

      switch (data.id) {
        case NODE_ID_MAIN_STREAM:
        case NODE_ID_SVIMGO_1:
        case NODE_ID_SVIMGO_2: {
          auto mediaEntity = pipeStream->getStream(data.id);
          const auto imageBuffer(data.img_buf);

          if (!mediaEntity) {
            CAM_ULOGM_ASSERT(false,
                            "invalid media entity of node(%s), please check it",
                            StringProvider::toString(data.id).c_str());
          }
          if (nodeIdList)
            *nodeIdList << "{e:" << pipemgr_->sensorHdrExposureAmount(sensorId_)
                        << " b:" << batchBufferAmount << "}";

          multiExposureNode = false;
          batchNode = false;

          if (pipemgr_->sensorHdrExposureAmount(sensorId_) > 1) {
            // vhdr case
            if (data.id == NODE_ID_MAIN_STREAM && fus_only) {
              multiExposureNode = false;
            } else {
              multiExposureDataHandleCnt++;
              multiExposureNode = true;

              if (imageBuffer && buffd == 0)
                buffd = imageBuffer->getFD(0);
            }
          } else if (batchBufferAmount > 1) {
            // smvr case
            batchDataHandleCnt++;
            batchNode = true;

            if (imageBuffer && buffd == 0)
              buffd = imageBuffer->getFD(0);
          } else if (imageBuffer) {
            V4L2Format fmt;
            status = pipemgr_->getFormat(mediaEntity, fmt);
            if (status == NSCam::toLiteral(EPipeMgr::NO_ERROR)) {
              // combine eImgFmt_BAYERXX with SENSOR_FORMAT_ORDER_XXX
              DLOGD("imageBuffer format(0x%x) colorArrangement(0x%x)",
                    imageBuffer->getImgFormat(),
                    imageBuffer->getColorArrangement());

              const uint32_t pixelFormat = pipemgr_->getPixelFormat(
                  (imageBuffer->getImgFormat() << 2) +
                  imageBuffer->getColorArrangement());
              const auto imageSize = imageBuffer->getImgSize();

              if (pixelFormat != fmt.PixelFormat() ||
                  imageSize.w != fmt.Width() ||
                  imageSize.h != fmt.Height() ||
                  imageBuffer->getBufStridesInBytes(0) != fmt.BytesPerLine(0)) {
                LOGD("change image format from %s to %s",
                    V4L2Format::toString(fmt.PixelFormat()).c_str(),
                    V4L2Format::toString(pixelFormat).c_str());
                fmt.SetPixelFormat(pixelFormat);
                fmt.SetRequestFd(request_fd);
                fmt.SetWidth(imageSize.w);
                fmt.SetHeight(imageSize.h);
                fmt.SetBytesPerLine(imageBuffer->getBufStridesInBytes(0), 0);
                pipemgr_->setFormat(mediaEntity, fmt);
              }
            } else {
              LOGE("get format failed status(%d) buffer(0x%" PRIxPTR ") fd(%d)",
                  status, reinterpret_cast<intptr_t>(imageBuffer), data.fd);
            }
          }
          break;
        }
        case NODE_ID_RAWI_2:
          multiExposureNode = false;
          if (pipemgr_->sensorHdrExposureAmount(sensorId_) > 1 &&
              pipemgr_->isM2M(sensorId_)) {
            multiExposureDataHandleCnt++;
            multiExposureNode = true;

            if (data.img_buf == nullptr)
              break;

            if (buffd == 0)
              buffd = data.img_buf->getFD(0);
          }
          break;
        case NODE_ID_RZH1N2TO_1:
        case NODE_ID_RZH1N2TO_2:
        case NODE_ID_RZH1N2TO_3: {
          auto mediaEntity = pipeStream->getStream(data.id);
          if (!mediaEntity) {
            CAM_ULOGM_ASSERT(false,
                            "invalid media entity of node(%s), please check it",
                            StringProvider::toString(data.id).c_str());
          }

          multiExposureNode = false;
          batchNode = false;

          struct v4l2_selection crop;
          crop.r.left = data.crop_region.p.x;
          crop.r.top = data.crop_region.p.y;
          crop.r.width = data.crop_region.s.w;
          crop.r.height = data.crop_region.s.h;
          crop.reserved[0] = request_fd;
          pipemgr_->setCrop(mediaEntity, crop);
          break;
        }
        case NODE_ID_YUVO_1:
        case NODE_ID_YUVO_2:
        case NODE_ID_YUVO_3:
        case NODE_ID_YUVO_4:
        case NODE_ID_YUVO_5:
        case NODE_ID_DRZS4NO_1:
        case NODE_ID_DRZS4NO_2:
        case NODE_ID_DRZS4NO_3: {
          auto mediaEntity = pipeStream->getStream(data.id);
          CAM_ULOGM_ASSERT(mediaEntity,
                          "invalid media entity of node(%s), please check it",
                          StringProvider::toString(data.id).c_str());

          multiExposureNode = false;
          batchNode = false;

          // smvr
          if (batchBufferAmount > 1) {
            batchDataHandleCnt++;
            batchNode = true;

            if (data.img_buf == nullptr)
              break;

            if (buffd == 0)
              buffd = data.img_buf->getFD(0);
          }

          // crop
          struct v4l2_selection crop;

          crop.r.left = data.crop_region.p.x;
          crop.r.top = data.crop_region.p.y;
          crop.r.width = data.crop_region.s.w;
          crop.r.height = data.crop_region.s.h;
          crop.reserved[0] = request_fd;

          pipemgr_->setCrop(mediaEntity, crop);
          break;
        }
        case NODE_ID_META_STATS_CFG:
        case NODE_ID_META_STATS_0:
        case NODE_ID_META_STATS_1:
        case NODE_ID_META_STATS_2:
        case NODE_ID_EXTMETA_STATS_0:
        case NODE_ID_EXTMETA_STATS_1:
        case NODE_ID_EXTMETA_STATS_2:
          multiExposureNode = false;
          batchNode = false;
          break;
        case NODE_ID_SV_MAIN_STREAM:
          multiExposureNode = false;
          batchNode = false;
          break;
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

      if (multiExposureNode) {
        if (multiExposureDataHandleCnt ==
            pipemgr_->sensorHdrExposureAmount(sensorId_)) {
          if (buffd > 0 && buffd != data.img_buf->getFD(0)) {
            LOGE("vhdr node(%d) buffd(%d) img_buf fd(%d) not use same blob !!!",
                data.id, buffd, data.img_buf->getFD(0));
            return -1;
          }

          multiExposureDataHandleCnt = 0;
          buffd = 0;

          if (status == (int32_t)EPipeMgr::NO_ERROR) {
            if (data.img_buf == nullptr)
              status = pipeStream->enque(request_fd, sensorId_, data.id,
                                        data.fd, _);
            else
              status = pipeStream->enque(request_fd, sensorId_, data.id,
                                        data.img_buf->getFD(0), _);

            if (status == (int32_t)EPipeMgr::NO_ERROR) {
              enque_node_cnt++;
            } else {
              LOGE("enque fail");
              return status;
            }
          }
        }
      } else if (batchNode) {
        if (batchDataHandleCnt == batchBufferAmount) {
          if (buffd > 0 && buffd != data.img_buf->getFD(0)) {
            LOGE("batch node(%d) buffd(%d) img_buf fd(%d) not use same blob !",
                data.id, buffd, data.img_buf->getFD(0));
            return -1;
          }

          batchDataHandleCnt = 0;
          buffd = 0;

          if (status == (int32_t)EPipeMgr::NO_ERROR) {
            if (data.img_buf == nullptr)
              status = pipeStream->enque(request_fd, sensorId_, data.id,
                                        data.fd, _);
            else
              status = pipeStream->enque(request_fd, sensorId_, data.id,
                                        data.img_buf->getFD(0), _);

            if (status == (int32_t)EPipeMgr::NO_ERROR) {
              enque_node_cnt++;
            } else {
              LOGE("enque fail");
              return status;
            }
          }
        }
      } else {
        if (status == (int32_t)EPipeMgr::NO_ERROR) {
          if (data.img_buf == nullptr)
            status = pipeStream->enque(request_fd, sensorId_, data.id,
                                      data.fd, _);
          else  // TODO(MTK): support multi-plane
            status = pipeStream->enque(request_fd, sensorId_, data.id,
                                      data.img_buf->getFD(0), _);

          if (status == (int32_t)EPipeMgr::NO_ERROR) {
            enque_node_cnt++;
          } else {
            LOGE("enque fail");
            return status;
          }
        }
      }
  }

  if (!enque_node_cnt) {
    LOGE("No configured node buffer enqueued!");
    return -1;
  }

  if (request_fd > 0) {
    job.setRequestFd(request_fd);
    pipemgr_->requestLicenseMgr_->raiseRequestEnqueued(
        request_fd, RequestLicenseMgr::SOURCE_SENSOR | sensorId_);
  }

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

  if (UNLIKELY(pipemgr_->mIsBufferDumpEnable))
    dumpJobQue_.add(job);

  // enque job to PipeStream for tracking
  {
    job.listener = std::move(shared_from_this());
    pipeStream->registerJob(job);
  }

  pipemgr_->release(std::move(license), false, false);

  LOGD("sensorId(%d) " JOB_PRI " requestFd(%d)%s bin(%d) portSel(%u) fs(%s) "
       "nodeIds(%s ) SensorCtrl{%s}",
       sensorId_, JOB_NUM(job.getJobId()), job.getRequestFd(),
       !pipemgr_->requestLicenseMgr_->isInInfoSet(job.getRequestFd()) ?
       "_released" : "",
       job.binSwitch, static_cast<uint32_t>(job.port_selector),
       StringProvider::toString(job.frameSync_).c_str(),
       nodeIdList ? nodeIdList->str().c_str() : "",
       StringProvider::toString(job.front_end_data.sensor_setting).c_str());

  return status;
}

/**
 * Priority Dequeue AFO buffer
 *
 * Priority deque AFO
 *
 * @param[in] job: a processed job descriptor with buffer fd
 * @return EPipeMgr::NO_ERROR if afo is already dequeued before
 *         EPipeMgr::AGAIN if afo is dequeued successfully and
 *         notify to deque again
 *         the other EPipeMgr code less than EPipeMgr::NO_ERROR
 *         means that cannot dequeue afo
 */
int32_t SensorPipe::afPriorityDeque(SensorPipeJob& job) {
  int32_t status = NSCam::toLiteral(EPipeMgr::NO_ERROR);

  // AFO priority deque
  for (auto& data : job.node_data) {
      if (data.id != NODE_ID_META_STATS_1 || data.frame_done != FRAME_UNDONE)
        continue;

      auto pipeStream = getBoundPipeStreamLocked(CHANNEL_ID_IMG0);
      if (UNLIKELY(!pipeStream)) {
        LOGE("sensor(%d) no pipestream or switch to another sensor",
          sensorId_);
        return NSCam::toLiteral(EPipeMgr::NO_OPERATION);
      }

      uint32_t _;
      uint64_t timestamp;
      bool badBuffer = false;
      status = pipeStream->deque(sensorId_, data.id, _, timestamp, badBuffer);
      if (status < NSCam::toLiteral(EPipeMgr::NO_ERROR))
        return status;

      data.timestamp_boot = static_cast<uint64_t>(timestamp);
      data.timestamp_mono = data.timestamp_boot;

      if (badBuffer)
        data.frame_done = FRAME_DONE_ERROR;
      else
        data.frame_done = FRAME_DONE_NO_ERROR;

      status = NSCam::toLiteral(EPipeMgr::AGAIN);

      DLOGD("AFO deque done, sensorId(%d) nodeId(%d) " JOB_PRI " "
            "requestFd(%d), badBuffer(%s)",
            sensorId_, data.id, JOB_NUM(job.getJobId()), job.getRequestFd(),
            badBuffer ? "1" : "0");
  }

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
int32_t SensorPipe::deque(SensorPipeJob& job) {
  CAM_TRACE_NAME(!CAM_TRACE_ENABLED()? "" :
      (sensorPipePrefix_ + __FUNCTION__).c_str());

  std::lock_guard<std::mutex> _lk(dequeueOpLock_);

  /* invalid when stream is off */
  {
    std::lock_guard<std::mutex> _l(stateLock_);
    if (state_ != SensorPipe::State::STREAM_ON &&
        state_ != SensorPipe::State::STREAM_ON_WITH_FRAME)
      return -EINVAL;
  }

  auto pipeStream = getBoundPipeStream(CHANNEL_ID_IMG0);
  if (UNLIKELY(!pipeStream)) {
    LOGE("sensor(%d) no pipestream or switch to another sensor", sensorId_);
    return NSCam::toLiteral(EPipeMgr::NO_OPERATION);
  }

  // 1. wait for incoming job
  {
    auto jobStatus = waitForJob(*pipeStream, job);
    if (!jobStatus.first || jobStatus.second != EPipeMgr::NO_ERROR)
      return NSCam::toLiteral(jobStatus.second);
  }

  CAM_TRACE_NAME(!CAM_TRACE_ENABLED()? "" :
      (std::string("req(") + std::to_string(job.requestFd_)
       + ") job(" + std::to_string(job.jobId_) + ")").c_str());

  // 2. wait semephore until the first enque
  if (UNLIKELY(!pipemgr_->haveEnqueued())) {
    CAM_TRACE_NAME(!CAM_TRACE_ENABLED() ?
      "" : (sensorPipePrefix_ + "waitEnqueued").c_str());

    std::unique_lock<std::mutex> _l(haveEnqueuedLock_);

    while (!haveEnqueuedCv_.wait_for(_l, std::chrono::milliseconds(1), [&] {
        if (pipemgr_->haveEnqueued())
            return true;
        return false; })) {
        LOGW("sensorId(%d) address(0x%" PRIxPTR ") no frame enqued yet,"
             " wait notify",
             sensorId_, reinterpret_cast<intptr_t>(this));
    }

    LOGD("sensorId(%d) exit wait enqueued condition", sensorId_);
  }

  int32_t status = NSCam::toLiteral(EPipeMgr::NO_ERROR);
  uint64_t boottime = 0;
  uint64_t monotime = 0;
  std::vector<struct DataInfo> reqNodeList;
  std::vector<struct DataInfo> doneNodeList;
  std::stringstream debugMsg;
  // collect nodeId for debug
  auto nodeIdList = pipemgr_->mLogdEn ?
      std::optional<std::stringstream>{""} : std::nullopt;

  uint64_t *pTimestamp = nullptr;

  // 3. handle deque
  bool jobDone = false;
  while (!jobDone && state_ == SensorPipe::State::STREAM_ON_WITH_FRAME) {
    // 3-1. deque afo
    size_t afoDequeFailureTimes = 0;
    do {
      status = afPriorityDeque(job);
      // afo is already dequeued successfully and re-entry, exit the loop
      if (status == NSCam::toLiteral(EPipeMgr::NO_ERROR))
        continue;

      // afo is ready, push the job to the front end of the job queue,
      // and notify the user to deque the remaining video node(s)
      if (status == NSCam::toLiteral(EPipeMgr::AGAIN)) {
        LOGD_IF(afoDequeFailureTimes != 0,
          "sensorId(%d) afo is ready after %zu times, here we go",
          sensorId_, afoDequeFailureTimes);

        if (pipeStream->hasFrontJob(sensorId_))
          pipeStream->deregisterAndRegisterJob(job, shared_from_this(), true);

        return status;
      }

      // afo is not ready, try again
      // NOTE(MTK): show such situation per 500 times roughly
      if (++afoDequeFailureTimes % 500 == 0)
        LOGW("sensorId(%d) afo is not ready after %zu times " JOB_PRI
             " requestFd(%d) isReleased(%d)",
             sensorId_, afoDequeFailureTimes, JOB_NUM(job.getJobId()),
             job.getRequestFd(),
             !pipemgr_->requestLicenseMgr_->isInInfoSet(job.getRequestFd()));

      continue;
    } while (status < NSCam::toLiteral(EPipeMgr::NO_ERROR) &&
             (state_ == SensorPipe::State::STREAM_ON ||
              state_ == SensorPipe::State::STREAM_ON_WITH_FRAME));

    // 3-2. deque the remaining video node(s)
    // reset stringstream
    debugMsg.str("");
    debugMsg.clear();

    if (nodeIdList) {
      nodeIdList->str("");
      nodeIdList->clear();
    }

    uint32_t batchBufferAmount = 0;
    for (auto& data : job.node_data) {
        /* collect nodeId for debug */
        if (nodeIdList)
          *nodeIdList << " " << data.channelId << ":" << data.id;

        // afo is already dequeued successfully and re-entry, exit the loop
        if (data.id == NODE_ID_META_STATS_1 && debugMsg.str().empty()) {
          reqNodeList.push_back(data);
          doneNodeList.push_back(data);

          if (nodeIdList)
            *nodeIdList << "(" <<
              StringProvider::toString(data.frame_done) << ")";

          continue;
        }

        auto pipeStream = getBoundPipeStreamLocked(data.channelId);
        if (UNLIKELY(!pipeStream)) {
          LOGE("sensor(%d) no pipestream or switch to another sensor",
            sensorId_);
          continue;
        }

        if (data.id == NODE_ID_YUVO_1 || data.id == NODE_ID_YUVO_2 ||
            data.id == NODE_ID_YUVO_3 || data.id == NODE_ID_YUVO_4 ||
            data.id == NODE_ID_YUVO_5 || data.id == NODE_ID_DRZS4NO_1 ||
            data.id == NODE_ID_DRZS4NO_2 || data.id == NODE_ID_DRZS4NO_3 ||
            data.id == NODE_ID_MAIN_STREAM)
                batchBufferAmount =
                  pipemgr_->getBatchBufferAmount(sensorId_, data.channelId);

        /* collect request node list */
        auto reqNode = std::find_if(
            reqNodeList.begin(), reqNodeList.end(), [data](auto x) {
              return ((x.id == data.id) && (x.channelId == data.channelId));
            });
        if (reqNode == reqNodeList.end())
          reqNodeList.push_back(data);

        /* deque only undone node */
        auto doneNode = std::find_if(
            doneNodeList.begin(), doneNodeList.end(), [data](auto x) {
              return ((x.id == data.id) && (x.channelId == data.channelId));
            });
        if ((doneNode == doneNodeList.end())) {
          if (data.frame_done != FRAME_UNDONE) {  // deque once
            if (nodeIdList)
              *nodeIdList << "(" <<
                StringProvider::toString(data.frame_done) << ")";
            continue;
          }

          uint64_t timestamp = 0;
          bool badBuffer = false;
          uint32_t _ = 0;
          status = pipeStream->deque(sensorId_, data.id, _,
                                     timestamp, badBuffer);
          if (status < NSCam::toLiteral(EPipeMgr::NO_ERROR)) {
            // deque failed
            debugMsg << " (" << data.id << "," << status << ")";
          } else {
            if (pipemgr_->isM2M(sensorId_)) {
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
              if (data.id == NODE_ID_META_STATS_0 && data.img_buf != nullptr) {
                struct mtk_cam_uapi_meta_raw_stats_0 *stats0 =
                  (struct mtk_cam_uapi_meta_raw_stats_0 *)
                    data.img_buf->getBufVA(0);

                pTimestamp = reinterpret_cast<uint64_t *>
                  (stats0->timestamp.timestamp_buf);

                data.timestamp_mono = *pTimestamp;
                monotime = *pTimestamp;
                data.timestamp_boot = *(pTimestamp + 1);
                boottime = *(pTimestamp + 1);
              } else if (data.id == NODE_ID_EXTMETA_STATS_0) {
                // NOTE:
                // 1. NODE_ID_META_STATS_0 provides
                //    external ISP processed RAW timestamp
                // 2. NODE_ID_EXTMETA_STATS_0 provides sensor sof timestamp
                data.timestamp_boot = timestamp;
                boottime = timestamp;
                data.timestamp_mono = data.timestamp_boot;
                DLOGD("node(%d:%s) boottime(%llu)",
                  data.id, StringProvider::toString(data.id).c_str(),
                  boottime * 1000);
              }
            }

            doneNodeList.push_back(data);

            data.frame_done =
              badBuffer ? FRAME_DONE_ERROR : FRAME_DONE_NO_ERROR;
          }

          if (nodeIdList)
            *nodeIdList << "(" <<
              StringProvider::toString(data.frame_done) << ")";
        }
    }

    LOGW_IF(!debugMsg.str().empty(), "deque failed <id,status> list: %s, "
            "sensorId(%d) " JOB_PRI " requestFd(%d) isReleased(%d)",
            debugMsg.str().c_str(), sensorId_, JOB_NUM(job.getJobId()),
            job.getRequestFd(),
            !pipemgr_->requestLicenseMgr_->isInInfoSet(job.getRequestFd()));

    // 3-3. deque the remaining video node(s) done,
    //      go to the next one video node
    if (doneNodeList.empty() || doneNodeList.size() != reqNodeList.size())
      continue;

    // 3-4. handle timestamp
    {
      // no check content, duplicate push -> bug
      LOGV("reqNodeList size:%zu doneNodeList size:%zu", reqNodeList.size(),
           doneNodeList.size());

      std::vector<uint64_t> batchBoottime;
      std::vector<uint64_t> batchMonotime;

      if (pipemgr_->isM2M(sensorId_)) {
        // batch mode with timestamp
        if (batchTimeEn_ && batchBufferAmount > 1 && boottime) {
          uint64_t samplingTime;

          if (lastFrameBoottime_) {
            if (boottime > lastFrameBoottime_)
              samplingTime =
                (boottime - lastFrameBoottime_) / batchBufferAmount;
            else
              samplingTime = 33000 / batchBufferAmount;
          } else {
            lastFrameBoottime_ = boottime - 33000;
            samplingTime = 33000 / batchBufferAmount;
          }

          for (int i = 0; i < batchBufferAmount; i++) {
            uint64_t frameTime = (i + 1) * samplingTime + lastFrameBoottime_;
            batchBoottime.push_back(frameTime);
            LOGV("boot frameTime:%llu", frameTime);
          }
        }

        // batch mode with timestamp
        if (batchTimeEn_ && batchBufferAmount > 1 && monotime) {
          uint64_t samplingTime;

          if (lastFrameMonotime_) {
            if (monotime > lastFrameMonotime_)
              samplingTime =
                (monotime - lastFrameMonotime_) / batchBufferAmount;
            else
              samplingTime = 33000 / batchBufferAmount;
          } else {
            lastFrameMonotime_ = monotime - 33000;
            samplingTime = 33000 / batchBufferAmount;
          }

          for (int i = 0; i < batchBufferAmount; i++) {
            uint64_t frameTime = (i + 1) * samplingTime + lastFrameMonotime_;
            batchMonotime.push_back(frameTime);
            LOGV("mono frameTime:%llu", frameTime);
          }
        }
      } else {
        // batch mode with timestamp
        if (batchTimeEn_ && batchBufferAmount > 1 && boottime) {
            for (int i = 0; i < batchBufferAmount; i++) {
                batchBoottime.push_back(*(pTimestamp + i*2 + 1));
                DLOGD("boot frameTime:%llu", *(pTimestamp + i*2 + 1));
            }
        }

        // batch mode with timestamp
        if (batchTimeEn_ && batchBufferAmount > 1 && monotime) {
            for (int i = 0; i < batchBufferAmount; i++) {
                batchMonotime.push_back(*(pTimestamp + i*2));
                DLOGD("mono frameTime:%llu", *(pTimestamp + i*2));
            }
        }
      }

      // cross reference
      uint32_t timeAssignCnt = 0;
      for (auto& data : job.node_data) {
          DLOGD("data.id(%d) boottime(%llu, %s) monotime(%llu, %s)",
            data.id,
            boottime, boottime > lastFrameBoottime_ ? "OK" : "NG",
            monotime, monotime > lastFrameMonotime_ ? "OK" : "NG");

          // batch mode with timestamp
          if (batchTimeEn_ && batchBufferAmount > 1 && boottime > 0) {
            switch (data.id) {
              case NODE_ID_MAIN_STREAM:
              case NODE_ID_YUVO_1:
              case NODE_ID_YUVO_2:
              case NODE_ID_YUVO_3:
              case NODE_ID_YUVO_4:
              case NODE_ID_YUVO_5:
              case NODE_ID_DRZS4NO_1:
              case NODE_ID_DRZS4NO_2:
              case NODE_ID_DRZS4NO_3: {
                if (boottime)
                  data.timestamp_boot = batchBoottime[timeAssignCnt];

                if (monotime)
                  data.timestamp_mono = batchMonotime[timeAssignCnt];

                if (timeAssignCnt + 1 >= batchBufferAmount) {
                  timeAssignCnt = 0;
                } else {
                  timeAssignCnt++;
                }
                break;
              }
              default: {
                // meta cfg input: mono time, other output: boot time
                if (boottime)
                  data.timestamp_boot = boottime;

                if (monotime)
                  data.timestamp_mono = monotime;
                break;
              }
            }

            continue;
          }

          // non-smvr
          // meta cfg input: mono time, other output: boot time
          if (boottime)
            data.timestamp_boot = boottime;

          if (monotime)
            data.timestamp_mono = monotime;
      }

      if (boottime)
        lastFrameBoottime_ = boottime;
      if (monotime)
        lastFrameMonotime_ = monotime;

      if (job.requestFd_ != -1) {
        LOGD("sensorId(%d) " JOB_PRI " requestFd(%d) nodeIds(%s ) ",
             sensorId_, JOB_NUM(job.getJobId()),
             job.getRequestFd(), nodeIdList ? nodeIdList->str().c_str() : "");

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

      // NOTE: the following RAW switch calling sequences cause deadlock:
      // 1. thread A found front job
      // 2. thread B found front job (step 1 and step 2 may be exchanged)
      // 3. thread A deregister front job
      // 4. thread A notify
      // 5. thread B wait (oops, step 4's notification is missed)
      //
      // to avoid forementioned calling sequences,
      // the critical section is adjusted to
      // assure the following calling sequences:
      // 1. thread A found front job and deregister it
      // 2. thread B found no front job and skip wait
      // or
      // 1. thread B found front job and wait
      // 2. thread A found front job, deregister it and notify
      // 3. thread B is awaken, found no front job and skip wait
      {
        std::lock_guard<std::mutex> _m(drainLock_);
        if (pipeStream->hasFrontJob(sensorId_))
          pipeStream->deregisterJob(job);
      }
      drainCv_.notify_one();

      jobDone = true;
    }
  }

  return NSCam::toLiteral(EPipeMgr::NO_ERROR);
}

std::pair<bool, EPipeMgr> SensorPipe::waitForJob(
  PipeStream& pipeStream, SensorPipeJob& job) {
  CAM_TRACE_NAME(!CAM_TRACE_ENABLED()? "" :
      (sensorPipePrefix_ + __FUNCTION__).c_str());

  // NOTE: ACDK (factory mode) no need to wait for the available job
  if (pipeStream.getEngineType() != EngineType::RAW)
    return { true, EPipeMgr::NO_ERROR };

  bool gotJob = false;
  bool hasPipeStream = true;

  std::unique_lock<std::mutex> _l(dequeueLock_);
  dequeueCv_.wait(_l, [&] {
    CAM_TRACE_NAME("PipeMgr.SP.deque.wait");

    // loop until the first job's coming
    auto[pipeJob , hasFrontJob] = pipeStream.frontJob(sensorId_);
    gotJob = hasFrontJob;

    {
      std::lock_guard<std::mutex> _l(stateLock_);

      // NOTE: When PipeStream is switched to the other SensorPipe instance
      // there is no need to not wait anymore
      if (UNLIKELY(!getBoundPipeStreamLocked(CHANNEL_ID_IMG0))) {
        hasPipeStream = false;
        return true;
      }

      if (!gotJob &&
          (state_ == SensorPipe::State::STREAM_ON ||
           state_ == SensorPipe::State::STREAM_ON_WITH_FRAME)) {
        LOGW("sensorId(%d) has no front job, wait again...", sensorId_);
        return false;
      }
    }

    // NOTE: When SensorPipe is stopping, the state transits from
    // STREAM_ON/STREAM_ON_WITH_FRAME to STREAM_OFF and
    // the deque condition is invoked.
    //
    // For a deque condtion, need to check the no job condition
    // before executing the deque flow.
    if (!gotJob)
      return true;

    // get a job from PipeStream
    job = pipeJob;

    return true;
  });

  if (UNLIKELY(!gotJob)) {
    LOGD("no job, do nothing");
    return { false, EPipeMgr::NO_ERROR };
  }

  if (UNLIKELY(!hasPipeStream)) {
    LOGE("sensor(%d) no pipestream or switch to another sensor", sensorId_);
    return { true, EPipeMgr::NO_OPERATION };
  }

  CAM_ULOGM_ASSERT(job.sensorId_ == sensorId_,
    "sensorId(%d): invalid job with sensorId(%d)", sensorId_, job.sensorId_);

  return { true, EPipeMgr::NO_ERROR };
}

void SensorPipe::enqueDataDump(std::string& dumpFile,
                               int64_t jobId,
                               uint32_t sequence) {
  auto pipeStream = getBoundPipeStream(CHANNEL_ID_IMG0);
  if (UNLIKELY(!pipeStream)) {
    LOGE("sensor(%d) no pipestream or switch to another sensor",
      sensorId_);
    return;
  }

  DataDumpJob dumpJob;
  int32_t pipeId = pipeStream->getEngineId();
  std::string dumpFileNamePosfix;
  dumpJob.frameIdx_ = sequence;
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
  LOGD("finish enqueue dump job:%" PRId64 " frame:%u", jobId, sequence);
  std::unique_lock<std::mutex> _ddl(dataDumpLock_);
  dataDumpCv_.notify_one();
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
    case SensorPipe::State::INACTIVE_WITH_SPARE_PIPE_STREAM:
      return "INACTIVE_WITH_SPARE_PIPE_STREAM";
    case SensorPipe::State::INACTIVE_WITHOUT_SPARE_PIPE_STREAM:
      return "INACTIVE_WITHOUT_SPARE_PIPE_STREAM";
    default:
      return "unknown";
  }
}

int32_t SensorPipe::dumpStream(std::string& from, std::string& to) {
  std::ifstream input(from, std::ifstream::binary);
  std::ofstream output(to, std::ofstream::binary);
  int bufferSize = 256;
  char* buffer = new char[bufferSize];

  while (!input.eof()) {
    input.read(buffer, bufferSize);

    if (input.gcount() > 0)
      output.write(buffer, bufferSize);

    LOGV("read(%ld) state:%d,%d,%d,%d", input.gcount(), input.good(),
         input.bad(), input.fail(), input.eof());
  }

  delete[] buffer;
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

  std::string dumpCtrlHandle = "/sys/kernel/debug/mtk_cam_dbg/" +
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

  std::string dumpCtrlHandle = "/sys/kernel/debug/mtk_cam_dbg/" +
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
  auto pipeStream = getBoundPipeStream(CHANNEL_ID_IMG0);
  if (UNLIKELY(!pipeStream)) {
    LOGE("sensorId(%d) no pipestream or switch to another sensor", sensorId_);
    return;
  }

  std::string dumpCtrlHandle = "/sys/kernel/debug/mtk_cam_dbg/" +
                               std::to_string(pipeStream->getEngineId()) +
                               "/ctrl";
  std::string dumpDataHandle = "/sys/kernel/debug/mtk_cam_dbg/" +
                               std::to_string(pipeStream->getEngineId()) +
                               "/data";
  std::string readStartCmdPrefix = "r:s:";
  std::string readStartCmd;
  std::string readEndCmdPrefix = "r:e:";
  std::string readEndCmd;
  std::string frameIdx;

  // start dump handler
  dataDumping_ = true;

  int openFd = ::open(dumpCtrlHandle.c_str(), O_RDWR, 0660);
  if (openFd < 0) {
    LOGW("sensorId(%d) open dump handler fail errno(%s)",
         sensorId_, strerror(errno));
    return;
  }
  FileDescriptor fd(openFd);

  while (dataDumping_ && (state_ == SensorPipe::State::STREAM_ON ||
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
      dumpStream(dumpDataHandle, dumpJob.dumpFileName_);
      LOGD("sensorId(%d) finish dump frame(%" PRId64 ")",
        sensorId_, dumpJob.frameIdx_);

      // stop read
      ::write(fd.get(), readEndCmd.data(), readEndCmd.length());
      dataDumpJobQue_.pop_front();
    } else {
      std::unique_lock<std::mutex> _ddl(dataDumpLock_);
      dataDumpCv_.wait(_ddl);
    }
  }

  stopDataDump();

  if (!dataDumpJobQue_.empty())
    dataDumpJobQue_.clear();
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
  if (status == EPipeMgr::NO_ERROR)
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
  CAM_TRACE_NAME(!CAM_TRACE_ENABLED()? "" :
      (sensorPipePrefix_ + __FUNCTION__).c_str());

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
 * Cancel waiting for a specific event
 *
 * Cancel specific event waiting before timeout.
 *
 * @return status code
 */
int32_t SensorPipe::cancelWait() {
  if (eventWaiting_) {
    eventWaiting_ = false;
  } else {
    LOGE("sensorId(%d) not waiting for any specific event", sensorId_);
    return -EINVAL;
  }
  return (int32_t)EPipeMgr::NO_ERROR;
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

void SensorPipe::onJobAvailable() {
  dequeueCv_.notify_one();
}

void SensorPipe::setBoundPipeStream(
    ChannelId channelId,
    std::shared_ptr<PipeStream> boundPipeStream) {
  if (channelId == CHANNEL_ID_IMG0) {
    std::lock_guard<std::mutex> _l(pipeStreamLock_);
    setBoundPipeStreamLocked(channelId, boundPipeStream);
    return;
  }

  std::lock_guard<std::mutex> _l(slavePipeStreamsLock_);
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
  std::lock_guard<std::mutex> _l(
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
  std::lock_guard<std::mutex> _l(sensorToSeninfLock_);
  return sensorToSeninf_.first;
}

SharedMediaEntity SensorPipe::getSensorInterface() const {
  std::lock_guard<std::mutex> _l(sensorToSeninfLock_);
  return sensorToSeninf_.second;
}

void SensorPipe::checkLicenseInQue() {
  auto pipeStream = getBoundPipeStream(CHANNEL_ID_IMG0);
  if (LIKELY(pipeStream && pipeStream->getEngineType() == EngineType::RAW)) {
    if (UNLIKELY(!pipeStream->isAllLicenseRelease())) {
      pipeStream->dumpJobQueue();
      pipemgr_->requestLicenseMgr_->dump();
      CAM_ULOGM_ASSERT(false,
                       "invalid request file descriptor release order. "
                       "sensorId(%d) has enqued buffers, but requestFd "
                       "NOT YET RELEASED before SensorPipe::stop",
                       sensorId_);
    }
  }
  pipemgr_->requestLicenseMgr_->clearTracking(
      RequestLicenseMgr::SOURCE_SENSOR | sensorId_);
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
  struct mtk_sensor_static_param staticParam;
  staticParam.scenario_id = sensorScenario;

  struct v4l2_ext_control ext_ctrl;
  ext_ctrl.id = V4L2_CID_MTK_SENSOR_STATIC_PARAM;
  ext_ctrl.size = sizeof(mtk_sensor_static_param);
  ext_ctrl.ptr = &staticParam;

  status = pipemgr_->tryControl(sensorToSeninf_.first, &ext_ctrl);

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

bool SensorPipe::isSensorVcFeature(
  uint32_t sensorScenario, VC_FEATURE vcFeature) const {
  std::shared_ptr<V4L2Device> baseDevice;
  sensorToSeninf_.first->getDevice(baseDevice);
  const V4L2Subdevice* subDevice =
      reinterpret_cast<const V4L2Subdevice*>(baseDevice.get());
  if (UNLIKELY(!subDevice)) {
    LOGE("sensorId(%d) invalid subDevice, do nothing", sensorId_);
    return false;
  }

  std::vector<uint32_t> allFeature;
  int32_t status = subDevice->GetVcfeature(sensorScenario, allFeature);
  if (status != NSCam::toLiteral(EPipeMgr::NO_ERROR)) {
    LOGE("sensorId(%d) failed(%d)", sensorId_, status);
    return false;
  }

  bool found = false;
  for (const auto feature : allFeature) {
    DLOGD("sensorScenario(%d) vc(%d)", sensorScenario, feature);

    if (feature == vcFeature)
      found = true;
  }

  LOGD_IF(found, "vcFeature(%d) is found", vcFeature);

  return found;
}

void SensorPipe::onFirstFrameQueued() {
  haveEnqueuedCv_.notify_all();
  LOGD("sensorPipe(%d) address(0x%" PRIxPTR ") haveEnqueuedCv_ notified",
       sensorId_, reinterpret_cast<intptr_t>(this));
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
    LOGD("sensorId(%d) PipeJobQue ReqJobId(%" PRId64 ")",
      reqJob.sensorId_, reqJob.getJobId());
  } else {
    LOGW("sensorId(%d) cannot find ReqJobId(%" PRId64 ") in PipeJobQue",
         reqJob.sensorId_, reqJob.getJobId());
  }

  return true;
}

void SensorPipe::PipeJobQue::add(SensorPipeJob const& reqJob) {
  std::lock_guard<std::mutex> _l(queLock_);
  LOGV("PipeJobQue add ReqJobId(%" PRId64 ")", reqJob.getJobId());
  que_.push_back(reqJob);
}

void SensorPipe::PipeJobQue::addFront(SensorPipeJob const& reqJob) {
  std::lock_guard<std::mutex> _l(queLock_);
  LOGV("PipeJobQue addFront ReqJobId(%" PRId64 ")", reqJob.getJobId());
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
    CAM_TRACE_NAME(!CAM_TRACE_ENABLED()? "" :
      (parent_.sensorPipePrefix_ + " fsync").c_str());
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
    CAM_TRACE_NAME(!CAM_TRACE_ENABLED()? "" :
      (parent_.sensorPipePrefix_ + " req_drained").c_str());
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
  parent_.handleEsdRecovery();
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
  if (!parent_.pipemgr_->mIsBufferDumpEnable)
    return;

  CAM_TRACE_NAME("req_dumped");

  SensorPipeJob job;
  bool gotJob = parent_.dumpJobQue_.get(0, job, true);

  if (gotJob) {
    LOGD("sensorId(%d) V4L2_EVENT_REQUEST_DUMPED, " \
         "jobId(%" PRId64 ") frame_seq(%u)",
         parent_.sensorId_, job.getJobId(), frameSync.frame_sequence);
    parent_.enqueDataDump(job.regDumpName_, job.getJobId(),
                  frameSync.frame_sequence);
    parent_.dumpJobQue_.del(job.getJobId());
  }
}

void SensorPipe::setExternalIspEventListener(
  std::unique_ptr<ExternalIspEventListener>&& listener) {
  std::lock_guard<std::mutex> _l(extIspListenerLock_);

  LOGD("sensorId(%d) set extIspListener(0x%" PRIxPTR ")",
    sensorId_, reinterpret_cast<intptr_t>(listener.get()));

  extIspListener_ = std::move(listener);
}

}  // namespace isp7
}  // namespace pipemgr
}  // namespace camsys
}  // namespace NSCam
