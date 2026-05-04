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

#define LOG_TAG "MtkCam/RawPipe"

#include <linux/videodev2.h>
#include <sys/mman.h>

#include <video/mtk_camera-v4l2-controls.h>
#include <video/mtk_camera-videodev2.h>

#include <internal/mtkcam-core/hw/camsys/pipe_mgr/utils/Log.h>
#include <internal/mtkcam-core/hw/camsys/pipe_mgr/isp7s/PipeMgr.h>
#include <internal/mtkcam-core/hw/camsys/pipe_mgr/isp7s/RawPipe.h>
#include <internal/mtkcam-core/hw/camsys/pipe_mgr/isp7s/StringProvider.h>
#include <internal/mtkcam-core/hw/camsys/pipe_mgr/isp7s/PipeStream.h>
#include <internal/mtkcam-core/hw/camsys/pipe_mgr/isp7s/RequestLicenseMgr.h>
#include <internal/mtkcam-core/hw/camsys/pipe_mgr/isp7s/ISPVersionAdaptor.h>
#include <mtkcam-core/hw/camsys/pipe_mgr/isp7/IRequestLicense.h>
#include <mtkcam-core/utils/Compiler.h>
#include <mtkcam-interfaces/utils/imgbuf/IImageBuffer.h>
#include <mtkcam-interfaces/utils/std/TypeTraits.h>
#include <mtkcam-interfaces/utils/std/Trace.h>
#include <mtkcam-interfaces/utils/sys/FileDescriptor.h>
#include <mtkcam-interfaces/perfCtrl/ICam3PerfCtrl.h>
#include <mtk_cam-meta.h>

#include <map>
#include <memory>
#include <tuple>
#include <vector>
#include <utility>
#include <sstream>
#include <string>
#include <limits>
#include <chrono>
#include <algorithm>

#include "mc/MediaEntity.h"  // TODO(MTK): define mc header library

CAM_ULOG_DECLARE_MODULE_ID(MOD_PIPEMGR_BASIC)

namespace NSCam {
namespace camsys {
namespace pipemgr {
namespace isp7 {

using ::NSCam::utils::sys::FileDescriptor;


// urgent data list
const RawPipe::PriorityNode RawPipe::sPriorityNodeIdList = {};

RawPipe::RawPipe(uint32_t const& rawPipeId,
                std::shared_ptr<PipeMgr> pipeMgr)
    : rawPipeId_(rawPipeId),
      pipemgr_(pipeMgr),
      state_(RawPipe::State::INIT),
      dataDumping_(false),
      lastFrameBoottime_(0),
      lastFrameMonotime_(0) {
  ::memset(&scenario_, 0, sizeof(scenario_));
}

RawPipe::RawPipe(RawPipe&& rawPipe)
    : rawPipeId_(rawPipe.rawPipeId_),
      pipemgr_(std::move(rawPipe.pipemgr_)),
      state_(RawPipe::State::INIT),
      dataDumping_(false),
      lastFrameBoottime_(0),
      lastFrameMonotime_(0) {
  ::memset(&scenario_, 0, sizeof(scenario_));
}

RawPipe::~RawPipe() {
  LOGD("rawPipeId(%d)", rawPipeId_);
}

/**
 * Retrieve the raw pipe id
 *
 * @return raw pipe id
 */
uint32_t RawPipe::getId() {
  return rawPipeId_;
}

/**
 * Start camsys streaming  [TO BE REMOVED]
 * In camsys driver, it will also try to make sensor streaming while
 * startSensor() is not called beforehand.
 *
 * @return status code
 */
int32_t RawPipe::start() {
  return start(nullptr);
}

/**
 * Start camsys streaming
 * In camsys driver, it will also try to make sensor streaming while
 * startSensor() is not called beforehand.
 *
 * @return status code
 */
int32_t RawPipe::start(std::shared_ptr<RawPipeJobListener_T> jobListener) {
  CAM_TRACE_NAME("PipeMgr.RP.start");
  int32_t status = NSCam::toLiteral(EPipeMgr::NO_ERROR);

  std::lock_guard<std::shared_mutex> _l(pipeStreamLock_);
  auto pipeStream = getBoundPipeStreamLocked();
  if (UNLIKELY(!pipeStream)) {
    LOGE("rawPipeId(%d) no pipestream or switch to another pipe", rawPipeId_);
    return NSCam::toLiteral(EPipeMgr::NO_OPERATION);
  }
  if (pipeStream &&
      pipemgr_->isEnableBufferDump(pipeStream->getEngineType()))
    startDataDump();

  if (!dequeHelper_) {
    dequeHelper_ = std::make_shared<DequeHelper>(pipemgr_->mLogdEn,
      UserType::RAW_PIPE, rawPipeId_, pipemgr_);
  }
  auto dequeListener = std::make_unique<DequeListenerImpl>(*this);
  dequeHelper_->appendDequeListener(std::move(dequeListener));

  dequeHelper_->setPipeStream(CHANNEL_ID_IMG0, pipeStream);

  dequeHelper_->startDequeLoop();
  status = pipemgr_->startRawPipe(rawPipeId_);
  dequeHelper_->waitIsRunning(true);

  {
    std::lock_guard<std::mutex> _l(jobListenerLock_);
    jobListener_ = jobListener;
  }

  {
    std::lock_guard<std::mutex> _l(stateLock_);
    if (status == NSCam::toLiteral(EPipeMgr::NO_ERROR) ||
        (pipeStream && pipeStream->isActive())) {
      if (state_ == RawPipe::State::INIT ||
          state_ == RawPipe::State::STREAM_OFF)
        state_ = RawPipe::State::STREAM_ON;
      else if (state_ == RawPipe::State::STREAM_OFF_WITH_FRAME)
        state_ = RawPipe::State::STREAM_ON_WITH_FRAME;
    }

  if (pipeStream &&
      pipemgr_->isEnableBufferDump(pipeStream->getEngineType())) {
        dataDumpThread_ = std::thread([this]() { dataDumpHandler(); });
    }
  }

  return status;
}

/**
 * Stop streaming
 *
 * @return status code
 */
int32_t RawPipe::stop(StopOption opt) {
  CAM_TRACE_NAME("PipeMgr.RP.stop");

  int32_t status = NSCam::toLiteral(EPipeMgr::NO_ERROR);

  bool hasPipeStream = true;
  auto pipeStream = getBoundPipeStream();
  if (UNLIKELY(!pipeStream)) {
    LOGW("rawPipeId(%d) no pipestream or switch to another sensor", rawPipeId_);
    hasPipeStream = false;
  }

  pipemgr_->requestLicenseMgr_->clearTracking(
      RequestLicenseMgr::SOURCE_RAW | rawPipeId_);

  {
    CAM_TRACE_NAME("waitStateLock");
    std::lock_guard<std::mutex> _l(stateLock_);
    if (state_ == RawPipe::State::STREAM_ON ||
        state_ == RawPipe::State::STREAM_ON_WITH_FRAME) {
      state_ = RawPipe::State::STREAM_OFF_IN_PROGRESS;
    }
  }

  bool exit = opt == StopOption::RELEASE_ALL ? true : false;
  if (dequeHelper_)
    dequeHelper_->stopDequeLoop(exit);

  if (LIKELY(hasPipeStream)) {
    {
      std::lock_guard<std::shared_mutex> _l(pipeStreamLock_);
      /* stream off all video nodes */
      status = pipemgr_->stopRawPipe(rawPipeId_, SP_STREAM_OFF, opt);
      /* unbind all pipestreams */
      status = pipemgr_->stopRawPipe(rawPipeId_, SP_UNBIND, opt);
    }
    pipeStream->removeEventAvailableListener();
  }

  if (dequeHelper_) {
    if (exit) {
      dequeHelper_->exitDequeLoop();
      dequeHelper_->removeDequeListener();
    } else {
      dequeHelper_->waitIsRunning(false);
    }
  }

  {
    std::lock_guard<std::mutex> _l(jobListenerLock_);
    jobListener_ = nullptr;
  }

  {
    // TODO(MTK): should we return here if not sastifying the state transition?
    std::lock_guard<std::mutex> _l(stateLock_);
    if (state_ == RawPipe::State::STREAM_OFF_IN_PROGRESS)
      state_ = RawPipe::State::STREAM_OFF;

    dataDumping_ = false;
    dequeueCv_.notify_all();
    dataDumpCv_.notify_all();

    /* clean job queue */
    LOGD("RawPipe(%d) clean job start", rawPipeId_);

    {
      std::lock_guard<std::mutex> _l(usedRequestFdsLock_);
      // close request file descriptor directly
      for (auto fd : usedRequestFds_)
        tryRecycle(fd);
      usedRequestFds_.clear();
    }

    if (LIKELY(hasPipeStream)) {
      do {
        const auto[job, hasFrontJob] = pipeStream->frontRawPipeJob(rawPipeId_);
        if (!hasFrontJob)
          break;
        pipeStream->deregisterRawPipeJob(job);
      } while (true);
    }

    bool gotJob = false;
    do {
      PipeJob pipeJob;
      gotJob = dumpJobQue_.get(0, pipeJob, true);
      if (gotJob)
        dumpJobQue_.del(pipeJob.getJobId());
    } while (gotJob);

    if (dataDumpThread_.joinable())
      dataDumpThread_.join();

    LOGD("RawPipe(%d) clean job end", rawPipeId_);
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
int32_t RawPipe::drain() {
  CAM_TRACE_NAME("PipeMgr.RP.drain");

  int32_t status = NSCam::toLiteral(EPipeMgr::NO_ERROR);

  auto pipeStream = getBoundPipeStream();
  if (UNLIKELY(!pipeStream)) {
    LOGE("rawPipeId(%d) no pipestream or switch to another sensor",
          rawPipeId_);
    return NSCam::toLiteral(EPipeMgr::NO_OPERATION);
  }

  {
    std::unique_lock<std::mutex> _l(drainLock_);
    drainCv_.wait(_l, [&] {
      if (pipeStream->hasFrontRawPipeJob(rawPipeId_)) {
        LOGD("rawPipeId(%d) is leaving, PipeStream job left(%zu)",
              rawPipeId_, pipeStream->rawPipeJobAmount());
        pipeStream->dumpRawPipeJobQueue();
        return false;
      }

      const auto jobLeft = pipeStream->rawPipeJobAmount();
      LOGD("rawPipeId(%d) is drained, PipeStream job left(%zu)",
            rawPipeId_, jobLeft);
      if (jobLeft != 0)
        pipeStream->dumpRawPipeJobQueue();

      return true;
    });
  }

  // notify the calling thread blocked in IRawPipe::waitUntilDrain()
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
int32_t RawPipe::waitUntilDrain() {
  CAM_TRACE_NAME("PipeMgr.RP.waitUntilDrain");

  int32_t status = NSCam::toLiteral(EPipeMgr::NO_OPERATION);

  auto pipeStream = getBoundPipeStream();
  if (UNLIKELY(!pipeStream)) {
    LOGE("rawPipeId(%d) no pipestream or switch to another sensor", rawPipeId_);
    return NSCam::toLiteral(EPipeMgr::NO_OPERATION);
  }

  // NOTE: a valid waitUntilDrain() call should meet suspend/resume use case
  LOGD("rawPipeId(%d) is waiting for PipeStream to be drained...", rawPipeId_);
  status = pipeStream->wait();
  LOGD("PipeStream is drained, here we go for rawPipeId(%d)", rawPipeId_);

  return status == 0 ?
    NSCam::toLiteral(EPipeMgr::NO_ERROR) : NSCam::toLiteral(EPipeMgr::ERROR);
}

int32_t RawPipe::setApuInfo(const struct NSApuDcUtil::AlgoInfo* algoInfo,
                              const RawPipeJob& job,
                              int32_t request_fd) {
  auto pipeStream = getBoundPipeStreamLocked();
  if (UNLIKELY(!pipeStream)) {
    LOGE("rawPipeId(%d) no pipestream or switch to another sensor", rawPipeId_);
    return NSCam::toLiteral(EPipeMgr::NO_OPERATION);
  }

  SharedMediaEntity subDevEntity;
  struct v4l2_ext_control ext_ctrl;
  struct mtk_cam_apu_info apu_info;
  std::shared_ptr<V4L2Subdevice> subDevice;
  struct media_entity_desc entityDesc;
  std::string entityName;

  int32_t status = (int32_t)EPipeMgr::NO_ERROR;

  memset(&ext_ctrl, 0, sizeof(ext_ctrl));
  ext_ctrl.id = V4L2_CID_MTK_CAM_APU_INFO;
  ext_ctrl.size = sizeof(apu_info);
  ext_ctrl.ptr = &apu_info;

  // set apu_info
  apu_info.vpu_i_point = static_cast<__u8>(job.APU_port_selector_in);
  apu_info.vpu_o_point = static_cast<__u8>(job.APU_port_selector_out);
  apu_info.sysram_en = algoInfo ? true : false;
  apu_info.opp_index = algoInfo ? algoInfo->img_info.isp_opp : 0;
  apu_info.block_y_size = algoInfo ? algoInfo->tile_height : 0;
  apu_info.apu_path = static_cast<__u8>(job.apuPath);

  subDevEntity = pipeStream->getEngine();
  subDevEntity->getDevice((std::shared_ptr<V4L2Device>&)subDevice);
  subDevEntity->getEntityDesc(entityDesc);
  entityName = entityDesc.name;
  entityName = entityName + " :subDevice->SetControl";

  DLOGD(
      "rawPipeId(%d):%s: APU DC Info: "
      "vpu_i_point(%d),vpu_o_point(%d),sysram_en(%d),opp_index(%d),"
      "block_y_size(%d),apu_path(%d)",
      rawPipeId_, entityName.c_str(), apu_info.vpu_i_point,
      apu_info.vpu_o_point, apu_info.sysram_en, apu_info.opp_index,
      apu_info.block_y_size, apu_info.apu_path);
  CAM_ULOGM_ASSERT(subDevice, "Get subDevice fail!");
  status = subDevice->SetControl(&ext_ctrl, request_fd);
  if (status != (int32_t)EPipeMgr::NO_ERROR)
    LOGE("rawPipeId(%d):%s: set APU DC info failed, %s",
         rawPipeId_, entityName.c_str(), strerror(errno));

  return status;
}


/**
 * Enqueue a buffer
 *
 * @param[in] job: buffer descriptor for a frame which can include multiple
 *                  DMA information
 * @param[in] license: RequestLicense this frame binds to
 * @return status code: EPipeMgr::NO_ERROR(0) means normal, < 0 means error
 */
int32_t RawPipe::enque(RawPipeJob& job,
                       std::unique_ptr<IRequestLicense>&& license) {
  CAM_TRACE_NAME("PipeMgr.RP.enque");

  {
    std::lock_guard<std::mutex> _l(stateLock_);
    CAM_ULOGM_ASSERT(state_ == RawPipe::State::STREAM_ON ||
                     state_ == RawPipe::State::STREAM_ON_WITH_FRAME,
                     "enque before stream on state(%d)", state_);
  }

  std::unique_lock lk0(enqueueOpLock_, std::defer_lock);
  std::shared_lock lk1(pipeStreamLock_, std::defer_lock);
  std::lock(lk0, lk1);

  auto pipeStream = getBoundPipeStreamLocked();
  if (UNLIKELY(!pipeStream)) {
    LOGE("rawPipeId(%d) no pipestream or switch to another sensor", rawPipeId_);
    return NSCam::toLiteral(EPipeMgr::NO_OPERATION);
  }

  int32_t status = (int32_t)EPipeMgr::NO_ERROR;
  int32_t request_fd = -1;

  if (license)
    request_fd = license->getFD();

  std::stringstream nodeIdList;
  job.rawpipeid_ = rawPipeId_;

  if (pipeStream->getEngineType() == EngineType::RAW) {
    SensorControl control;

    control.id = V4L2_CID_MTK_CAM_SYNC_ID;
    control.value = job.syncId_;
    control.request_fd = request_fd;

    status =
        pipemgr_->setControl(pipeStream->getEngine(), control, false, false);

    if (status != (int32_t)EPipeMgr::NO_ERROR)
      return status;
  }

  if (job.apuPath == APUPath::APU_NONE) {
    DLOGD("Adopting normal frame mode(rawi)");

    // no need to query APU info, set APU info to nullptr (use default value)
    status = setApuInfo(nullptr, job, request_fd);
    if (status != (int32_t)EPipeMgr::NO_ERROR)
      LOGE("rawId(%d) set APU info fail", rawPipeId_);
  } else if (job.apuPath == APUPath::APU_FRAME_MODE) {
    DLOGD("Adopting APU frame mode(ipui)");

    // no need to query APU info, set APU info to nullptr (use default value)
    status = setApuInfo(nullptr, job, request_fd);
    if (status != (int32_t)EPipeMgr::NO_ERROR)
      LOGE("rawId(%d) set APU info fail", rawPipeId_);
  } else {
    DLOGD("Adopting APU DC mode");
    // query APU algo info
    struct NSApuDcUtil::AlgoInfo* algoInfo;
    algoInfo = NSApuDcUtil::IApuDcUtil::GetApuAlgoInfo(job.apuToken);

    // notify APU to deque
    NSApuDcUtil::IApuDcUtil::ApuDeque(job.apuToken);

    // send APU algo info to camsys driver
    status = setApuInfo(algoInfo, job, request_fd);
    if (status != (int32_t)EPipeMgr::NO_ERROR)
      LOGE("rawId(%d) set APU DC info fail", rawPipeId_);
  }

  // parse and enque all node info from job
  int enque_node_cnt = 0;

  int multiExposureDataHandleCnt = 0;
  bool multiExposureNode = false;
  int buffd = 0;
  uint32_t _;

  /**
   * For multi-exposure/batch image node data,
   * same node data will be listed side by side.
   */
  for (DataInfo const& data : job.node_data) {
      status = NSCam::toLiteral(EPipeMgr::NO_ERROR);
      nodeIdList << " " << data.id;

      switch (data.id) {
        case NODE_ID_MAIN_STREAM: {
          auto mediaEntity = pipeStream->getStream(data.id);

          if (!mediaEntity) {
            CAM_ULOGM_ASSERT(false,
                            "invalid media entity of node(%s), please check it",
                            StringProvider::toString(data.id).c_str());
          }

          multiExposureNode = false;

          if (pipemgr_->rawpipeHdrExposureAmount(rawPipeId_) > 1) {
            multiExposureDataHandleCnt++;
            multiExposureNode = true;

            if (data.img_buf == nullptr)
              break;

            if (buffd == 0)
              buffd = data.img_buf->getFD(0);
          } else if (data.img_buf) {
            V4L2Format fmt;
            status = pipemgr_->getFormat(mediaEntity, fmt);
            if (status == NSCam::toLiteral(EPipeMgr::NO_ERROR)) {
              uint32_t pixelFormat;
              // combine eImgFmt_BAYERXX with SENSOR_FORMAT_ORDER_XXX
              pixelFormat = (data.img_buf->getImgFormat() << 2) +
                            data.img_buf->getColorArrangement();
              pixelFormat = pipemgr_->getPixelFormat(pixelFormat);

              if (pixelFormat != fmt.PixelFormat()) {
                LOGD("fmt change to:%x", pixelFormat);
                fmt.SetPixelFormat(pixelFormat);
                pipemgr_->setFormat(mediaEntity, fmt);
              }
            } else {
              LOGE("get format failed status(%d) buffer(0x%" PRIxPTR ") fd(%d)",
                status, reinterpret_cast<intptr_t>(data.img_buf), data.fd);
            }
          }
          break;
        }
        case NODE_ID_RAWI_2:
          multiExposureNode = false;
          if (pipemgr_->rawpipeHdrExposureAmount(rawPipeId_) > 1) {
            multiExposureDataHandleCnt++;
            multiExposureNode = true;

            if (data.img_buf == nullptr)
              break;

            if (buffd == 0)
              buffd = data.img_buf->getFD(0);
          }
          break;
        case NODE_ID_RZH1N2TO_2: {
          auto mediaEntity = pipeStream->getStream(data.id);
          if (!mediaEntity) {
            CAM_ULOGM_ASSERT(false,
                            "invalid media entity of node(%s), please check it",
                            StringProvider::toString(data.id).c_str());
          }

          multiExposureNode = false;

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
        case NODE_ID_RZH1N2TO_1:
        case NODE_ID_RZH1N2TO_3:
        case NODE_ID_DRZB2NO_1: {
          auto mediaEntity = pipeStream->getStream(data.id);
          CAM_ULOGM_ASSERT(mediaEntity,
                          "invalid media entity of node(%s), please check it",
                          StringProvider::toString(data.id).c_str());

          multiExposureNode = false;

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
            const auto imageBuffer(data.img_buf);
            if (imageBuffer) {
              V4L2Format fmt;
              status = pipemgr_->getFormat(mediaEntity, fmt);
              if (status == NSCam::toLiteral(EPipeMgr::NO_ERROR)) {
                // combine eImgFmt_BAYERXX with SENSOR_FORMAT_ORDER_XXX
                DLOGD("imageBuffer format(0x%x) colorArrangement(0x%x)",
                      imageBuffer->getImgFormat(),
                      imageBuffer->getColorArrangement());

                auto isFullG = [&](const int32_t& in) -> bool {
                  return in == eImgFmt_FG_BAYER12_PAK_3PLANE ||
                        in == eImgFmt_FG_BAYER10_PAK_3PLANE ||
                        in == eImgFmt_FG_BAYER8_PAK_3PLANE ||
                        in == eImgFmt_FG_BAYER12_PAK_2PLANE ||
                        in == eImgFmt_FG_BAYER10_PAK_2PLANE ||
                        in == eImgFmt_FG_BAYER8_PAK_2PLANE;
                };

                auto is4PBayer = [&](const int32_t& in) -> bool {
                  return in == eImgFmt_RGB12_PAK_4PLANE;
                };

                auto isBayerFmt = [&](const int32_t& in) -> bool {
                  return (::NSCam::isHalRawFormat(
                            static_cast<NSCam::EImageFormat>(in)) ||
                          ::NSCam::isHalUnpackRawFormat(
                            static_cast<NSCam::EImageFormat>(in)) ||
                          is4PBayer(in)) && (!isFullG(in));
                };

                uint32_t pixelFormat;
                if (isBayerFmt(imageBuffer->getImgFormat()))
                  pixelFormat = pipemgr_->getPixelFormat(
                                (imageBuffer->getImgFormat() << 2) +
                                  imageBuffer->getColorArrangement());
                else
                  pixelFormat =
                    pipemgr_->getPixelFormat(imageBuffer->getImgFormat());

                const auto imageSize = imageBuffer->getImgSize();

                if (pixelFormat != fmt.PixelFormat() ||
                    imageSize.w != fmt.Width() ||
                    imageSize.h != fmt.Height() ||
                    imageBuffer->getBufStridesInBytes(0) !=
                    fmt.BytesPerLine(0)) {
                  LOGD("NodeId(%d) change image format from %s to %s",
                      data.id,
                      V4L2Format::toString(fmt.PixelFormat()).c_str(),
                      V4L2Format::toString(pixelFormat).c_str());
                  fmt.SetPixelFormat(pixelFormat);
                  fmt.SetWidth(imageSize.w);
                  fmt.SetHeight(imageSize.h);
                  fmt.SetBytesPerLine(imageBuffer->getBufStridesInBytes(0), 0);
                  pipemgr_->setFormat(mediaEntity, fmt);
                }
              } else {
                LOGE("get format failed status(%d) buffer(0x%" PRIxPTR " ) "
                     "fd(%d)", status,
                     reinterpret_cast<intptr_t>(imageBuffer), data.fd);
              }
            }
          }

          break;
        }
        case NODE_ID_META_STATS_CFG:
        case NODE_ID_META_STATS_0:
        case NODE_ID_META_STATS_1:
          multiExposureNode = false;
          break;
        case NODE_ID_SV_MAIN_STREAM:
        case NODE_ID_SV_EXT_STREAM:
          multiExposureNode = false;
          break;
        default:
          LOGW("try to enque unsupported node:%d", data.id);
          status = -1;
          break;
      }

      if (multiExposureNode) {
        if (multiExposureDataHandleCnt ==
            pipemgr_->rawpipeHdrExposureAmount(rawPipeId_)) {
          if (buffd > 0 && buffd != data.img_buf->getFD(0)) {
            LOGE("vhdr node(%d) buffd(%d) img_buf fd(%d) not use same blob !!!",
                data.id, buffd, data.img_buf->getFD(0));
            return -1;
          }

          multiExposureDataHandleCnt = 0;
          buffd = 0;

          if (status == (int32_t)EPipeMgr::NO_ERROR) {
            if (data.img_buf == nullptr)
              status = pipeStream->enque(license->getFD(), rawPipeId_,
                                          data.id, data.fd, _);
            else
              status = pipeStream->enque(license->getFD(), rawPipeId_,
                                          data.id, data.img_buf->getFD(0), _);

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
            status = pipeStream->enque(license->getFD(), rawPipeId_,
                                        data.id, data.fd, _);
          else  // TODO(MTK): support multi-plane
            status = pipeStream->enque(license->getFD(), rawPipeId_,
                                        data.id, data.img_buf->getFD(0), _);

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
        request_fd, RequestLicenseMgr::SOURCE_RAW | rawPipeId_);
    LOGD("rawPipeId(%d) " JOB_PRI " requestFd(%d) nodeIDs(%s ) portSel(%u) "
         "portSelAPU{in(%u), out(%u)}, apuToken(%ld), apuPath(%u)",
        rawPipeId_, JOB_NUM(job.getJobId()), job.getRequestFd(),
        nodeIdList.str().c_str(), static_cast<uint32_t>(job.port_selector),
        static_cast<uint32_t>(job.APU_port_selector_in),
        static_cast<uint32_t>(job.APU_port_selector_out),
        job.apuToken, static_cast<uint32_t>(job.apuPath));
  }

  if (pipeStream &&
      pipemgr_->isEnableBufferDump(pipeStream->getEngineType()) &&
      dataDumping_) {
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

  {
    std::lock_guard<std::mutex> _l(usedRequestFdsLock_);
    usedRequestFds_.emplace_back(job.getRequestFd());
  }

  {
    std::lock_guard<std::mutex> _l(stateLock_);
    if (state_ == RawPipe::State::INIT ||
        state_ == RawPipe::State::STREAM_OFF)
      state_ = RawPipe::State::STREAM_OFF_WITH_FRAME;
    else if (state_ == RawPipe::State::STREAM_ON)
      state_ = RawPipe::State::STREAM_ON_WITH_FRAME;
  }

  job.listener = std::move(shared_from_this());
  pipeStream->registerRawPipeJob(job);

  pipemgr_->release(std::move(license), false, true);
  return status;
}

std::pair<bool, EPipeMgr> RawPipe::waitForJob(
  PipeStream& pipeStream, RawPipeJob& job) {
  CAM_TRACE_NAME("PipeMgr.RP.waitForJob");

  bool gotJob = false;
  bool hasPipeStream = true;

  std::unique_lock<std::mutex> _l(dequeueLock_);
  dequeueCv_.wait(_l, [&] {
    CAM_TRACE_NAME("PipeMgr.RP.deque.wait");

    // loop until the first job's coming
    auto[pipeJob , hasFrontJob] = pipeStream.frontRawPipeJob(rawPipeId_);
    gotJob = hasFrontJob;

    {
      std::lock_guard<std::mutex> _l(stateLock_);

      // NOTE: When PipeStream is switched to the other SensorPipe instance
      // there is no need to not wait anymore
      if (UNLIKELY(!getBoundPipeStreamLocked())) {
        hasPipeStream = false;
        return true;
      }

      if (!gotJob &&
          (state_ == RawPipe::State::STREAM_ON ||
           state_ == RawPipe::State::STREAM_ON_WITH_FRAME)) {
        LOGW("rawPipeId(%d) has no front job, wait again...", rawPipeId_);
        return false;
      }
    }

    // NOTE: When RawPipe is stopping, the state transits from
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
    LOGW("no job, do nothing");
    return { false, EPipeMgr::ERROR };
  }

  if (UNLIKELY(!hasPipeStream)) {
    LOGE("rawPipeId(%d) no pipestream or switch to another sensor", rawPipeId_);
    return { true, EPipeMgr::NO_OPERATION };
  }

  CAM_ULOGM_ASSERT(job.rawpipeid_ == rawPipeId_,
    "rawPipeId(%d): invalid job with rawPipeId(%d)", rawPipeId_,
                                                     job.rawpipeid_);

  // wait semephore until the first enque
  if (UNLIKELY(!pipemgr_->haveEnqueued())) {
    CAM_TRACE_NAME(!CAM_TRACE_ENABLED() ? "" : "RP.waitEnqueued");

    std::unique_lock<std::mutex> _l(haveEnqueuedLock_);

    while (!haveEnqueuedCv_.wait_for(_l, std::chrono::milliseconds(1), [&] {
        if (pipemgr_->haveEnqueued())
            return true;
        return false; })) {
        LOGW("rawPipeId(%d) address(0x%" PRIxPTR ") no frame enqued yet,"
             " wait notify",
              rawPipeId_, reinterpret_cast<intptr_t>(this));
    }

    LOGD("rawPipeId(%d) exit wait enqueued condition", rawPipeId_);
  }

  return { true, EPipeMgr::NO_ERROR };
}

/**
 * Dequeue urgent buffers
 *
 * NOTE: The job is partially updated for urgent buffers and
 * needs be fully updated by RawPipe::deque().
 *
 * @param[in] pipeStream: the bounded pipeStream and its channel ID
 *            is assumed to be CHANNEL_ID_IMG0 currently
 * @param[in] job: a processed job descriptor with buffer fd
 * @return the first element is
 *        NSCam::toLiteral(EPipeMgr::NO_ERROR) if partial update success
 *        NSCam::toLiteral(EPipeMgr::AGAIN) if
 *        the partial updated job still have inflight node(s), or
 *        other error code if error occurs
 *
 *        the second element is meaningful if and only if
 *        the first one is EPipeMgr::NO_ERROR;
 *        it is true if need to
 *        proceed the remaining flow of RawPipe::deque()
 */
std::pair<int32_t, bool> RawPipe::priorityDeque(
  std::shared_ptr<PipeStream> pipeStream, RawPipeJob& job) {
  CAM_TRACE_NAME("PipeMgr.RP.priorityDeque");

  // 1-1. check the existence of inflight nodes
  std::vector<NodeId> nodeIdList = job.getInflightNodeIds();

  CAM_ULOGM_ASSERT(!nodeIdList.empty(),
    "rawPipeId(%d) " JOB_PRI " requestFd(%d) has no inflight node, "
    "do nothing", rawPipeId_, JOB_NUM(job.getJobId()), job.getRequestFd());

  // 1-2. join the next-to-the-front jobs' priority inflight video node(s)
  // if exists for cross dequeue
  {
    for (const auto [priorityNodeId, channelId, _1, _2] : sPriorityNodeIdList) {
      auto search =
        std::find(nodeIdList.cbegin(), nodeIdList.cend(), priorityNodeId);

      // visit the next priority node if the node list has already
      // contained the priority node
      if ((search != nodeIdList.cend()))
        continue;

      // join the inflight priority node into the node ID list if exists
      const auto inflightNodeIdList =
        pipeStream->getInflightVideoNodesByRawPipeId(
        rawPipeId_, { { priorityNodeId, channelId } });
      nodeIdList.insert(
        nodeIdList.end(), inflightNodeIdList.begin(), inflightNodeIdList.end());
    }
  }

  if (state_ == RawPipe::State::STREAM_ON_WITH_FRAME) {
    // 2-1. get all inflight capture video nodes from
    //      all bound PipeStream instances
    auto inflightCaptureNodes =
      pipeStream->getInflightVideoNodesByNodeId(nodeIdList);
    auto& nodeIds(inflightCaptureNodes.first);
    auto& devices(inflightCaptureNodes.second);
    std::vector<PipeStream*> engines(nodeIds.size(), pipeStream.get());
    // NOTE: since the urgent data belongs to raw hardware engine currently,
    //       we can skip the slave pipeStream search in safety.
    //       enable this part if the urgent data is provided by
    //       slave pipsTream(s) in future.
    // {
    //   std::lock_guard<std::mutex> _l(slavePipeStreamsLock_);
    //   for (auto& [channelId, slavePipeStream] : slavePipeStreams_) {
    //     auto inflightSlaveCaptureNodes =
    //       slavePipeStream->getInflightVideoNodesByNodeId(nodeIdList);
    //     auto& slaveNodeIds(inflightSlaveCaptureNodes.first);
    //     auto& slaveDevices(inflightSlaveCaptureNodes.second);
    //     std::move(slaveNodeIds.begin(), slaveNodeIds.end(),
    //       std::back_inserter(nodeIds));
    //     std::move(slaveDevices.begin(), slaveDevices.end(),
    //       std::back_inserter(devices));
    //     engines.insert(
    //       engines.end(), slaveNodeIds.size(), slavePipeStream.get());
    //   }
    // }

    // 2-2. return if has no urgent data
    if (UNLIKELY(nodeIds.empty())) {
      LOGD("rawPipeId(%d) has no urgent data, continue to full deque",
            rawPipeId_);
      return { NSCam::toLiteral(EPipeMgr::NO_ERROR), true };
    }

    // 2-3. poll all inflight capture video nodes
    int status = epoller_.adjustMonitoredFDs(std::move(devices));
    CAM_ULOGM_ASSERT(status == 0, "RawPipeId(%u) epoll_ctl fail with errno(%s)",
                                   rawPipeId_, strerror(errno));
    std::pair<int, std::vector<epoll_event>> pollStatus;
    std::vector<size_t> hasDataToReadList;
    size_t priorityNodeCount = 0;

    // TODO(MTK): catch the first request enque timing to remove the while loop
    size_t tryAgain = 0;
    auto debugMsg = pipemgr_->mLogdEn ?
        std::optional<std::stringstream>{""} : std::nullopt;
    while (state_ == RawPipe::State::STREAM_ON_WITH_FRAME) {
      bool showDebugInfo = ++tryAgain % 500 == 0;
      pollStatus = epoller_.Poll(2000);
      bool hasError = pollStatus.first == -1;
      bool noFileDescriptorsReady = pollStatus.first == 0;

      // 1. has error or
      // 2. timed out since there is no file descriptor is ready
      // TODO(MTK): the file desriptors' status may cross several requests
      // check if need to dump all inflight jobs' status
      if (UNLIKELY(hasError || noFileDescriptorsReady)) {
        CAM_TRACE_NAME(hasError ?
          ("errno(" + std::string(strerror(errno)) + ")").c_str() : "timeout");
        for (size_t i = 0; i < pollStatus.second.size(); ++i) {
          LOGE("VideoNodeGrabFrame %s rawPipeId(%d) nodeId(%d=%s) engine(%s) "
               JOB_PRI " requestFd(%d) isReleased(%d)",
            hasError ? strerror(errno) : "timeout",
            rawPipeId_, nodeIds[i],
            StringProvider::toString(nodeIds[i]).c_str(),
            engines[i]->getEngine()->getName(),
            JOB_NUM(job.getJobId()), job.getRequestFd(),
            !pipemgr_->requestLicenseMgr_->isInInfoSet(job.getRequestFd()));

          // dump inflight job queue for job information in detail
          pipeStream->dump();
        }

        auto status =
          NSCam::toLiteral(hasError ? EPipeMgr::ERROR : EPipeMgr::TIMEOUT);
        return { status, false };
      }

      for (size_t i = 0; i < pollStatus.second.size(); ++i) {
        auto& status(pollStatus.second[i]);
        size_t idx = status.data.u32;
        bool hasDataToRead = (status.events & POLLIN)  == POLLIN;
        bool canWriteData  = (status.events & POLLOUT) == POLLOUT;

        LOGD_IF(showDebugInfo,
              "engineId(%d) engineType(%s) node(%d:%s) poll timeout(%s) "
              "events(0x%x, hasData(%s), canPutData(%s))",
          engines[idx]->getEngineId(),
          StringProvider::toString(engines[idx]->getEngineType()).c_str(),
          nodeIds[idx], StringProvider::toString(nodeIds[idx]).c_str(),
          pollStatus.first == 0 ? "yes" : "no",
          status.events,
          hasDataToRead ? "yes" : "no",
          canWriteData  ? "yes" : "no");

        if (hasDataToRead) {
          auto &nodeId(nodeIds[idx]);
          for (const auto [priorityNodeId, _1, _2, _3] : sPriorityNodeIdList) {
            if (nodeId == priorityNodeId)
              ++priorityNodeCount;
          }

          hasDataToReadList.push_back(idx);

          if (debugMsg) {
            *debugMsg << "|" << nodeId << ":" <<
            StringProvider::toString(nodeId);
          }
        }
      }

      if (!hasDataToReadList.empty()) {
        DLOGD("has data to read: rawPipeId(%d) node(%s|)",
          rawPipeId_, debugMsg->str().c_str());
        break;
      }

      LOGD_IF(showDebugInfo, "has no data to read, try again(%zu)...",
        tryAgain);
    }

    // NOTE: check if having non-priority node to read
    const bool hasNonPriorityNode =
      ((hasDataToReadList.size() - priorityNodeCount) == 0) ?  false : true;

    if (hasNonPriorityNode)
      CAM_TRACE_NAME("hasNonPriorityNode");

    // 2-4. handle capture video nodes's deque and timestamp
    size_t remainingDataCount = hasDataToReadList.size();
    for (const auto index : hasDataToReadList) {
      auto &engine(engines[index]);
      auto &nodeId(nodeIds[index]);

      // bypass non-priority node
      auto search = std::find_if(
        sPriorityNodeIdList.cbegin(), sPriorityNodeIdList.cend(),
        [&](const auto& node) { return nodeId == std::get<0>(node); });
      if (search == sPriorityNodeIdList.end()) {
        LOGV("rawPipeId(%d) node(%d:%s) is non priority node and "
             "do nothing, remainingDataCount(%zu) priorityNodeCount(%zu)",
              rawPipeId_,
              nodeId, StringProvider::toString(nodeId).c_str(),
              remainingDataCount, priorityNodeCount);
        continue;
      }

      // handle priority node from here
      uint32_t _;
      uint64_t timestamp;
      bool badBuffer = false;
      auto pipeStream(engine);

      {
        auto status = pipeStream->dequeWithoutPoll(
          rawPipeId_, nodeId, _, timestamp, badBuffer);
        if (status < NSCam::toLiteral(EPipeMgr::NO_ERROR))
          return  { status, false };
      }

      // TODO(MTK): reduce copy here
      RawPipeJob partialJob;
      DataInfo data;
      data.id             = nodeId;
      data.channelId      = CHANNEL_ID_IMG0;
      data.timestamp_boot = timestamp;
      data.timestamp_mono = timestamp;
      data.frame_done = badBuffer ? FRAME_DONE_ERROR : FRAME_DONE_NO_ERROR;
      auto [status, isFrontJob] = pipeStream->updateInflightJob(
        rawPipeId_, data, partialJob, std::get<2>(*search));
      if (status < NSCam::toLiteral(EPipeMgr::NO_ERROR))
        return { status, false };

      --remainingDataCount;

      LOGW_IF(!pipeStream->hasFrontRawPipeJob(rawPipeId_),
        "rawPipeId(%d) has no front job, maybe in flush stage...", rawPipeId_);

      // because partial job is updated by PipeStream::updateInflightJob(),
      // copy its content to the returned job
      job = partialJob;

      if (UNLIKELY(isFrontJob && partialJob.getInflightNodeIds().empty())) {
        // no need to try again since
        // the job has no inflight video node to be dequeued
        LOGD("rawPipeId(%d) " JOB_PRI " requestFd(%d) doneNode(%d:%s) "
             "totalNode(%s) badBuffer(%s) "
             "partial deque done, finish job!!!",
              rawPipeId_, JOB_NUM(job.getJobId()),
              job.getRequestFd(),
              data.id, StringProvider::toString(data.id).c_str(),
              debugMsg ? debugMsg->str().c_str() : "",
              badBuffer ? "yes" : "no");

        tryRecycleUsedRequestFd();

        {
          std::lock_guard<std::mutex> _m(drainLock_);
          auto status = pipeStream->deregisterRawPipeJob(job);
          if (UNLIKELY(status < EPipeMgr::NO_ERROR))
            return { NSCam::toLiteral(status), false };
        }

        drainCv_.notify_one();

        if (status == NSCam::toLiteral(EPipeMgr::NO_ERROR) &&
            pipemgr_->isEnableBufferDump(pipeStream->getEngineType()) &&
            job.regDumpData_ && dataDumping_) {
          if (dequeDataDump(job) != NSCam::toLiteral(EPipeMgr::NO_ERROR)) {
            LOGW("rawPipeId(%d) " JOB_PRI " cannot get data dump",
            rawPipeId_, JOB_NUM(job.getJobId()));
          }
        }

        // no need to proceed the remaining flow of RawPipe::deque()
        return { NSCam::toLiteral(EPipeMgr::NO_ERROR), false };
      } else {
        // finish this round and let CamCtrl to try again since
        // the partial updated job has inflight video node(s)
        DLOGD("rawPipeId(%d) " JOB_PRI " requestFd(%d) doneNode(%d:%s) "
             "totalNode(%s) badBuffer(%s) "
             "partial deque done, try again",
              rawPipeId_, JOB_NUM(job.getJobId()),
              job.getRequestFd(),
              data.id, StringProvider::toString(data.id).c_str(),
              debugMsg ? debugMsg->str().c_str() : "",
              badBuffer ? "yes" : "no");

        // no need to proceed the remaining flow of RawPipe::deque()
        return { NSCam::toLiteral(EPipeMgr::AGAIN), false };
      }

      break;
    }

    if (UNLIKELY(DynamicLog::level() > 0 && debugMsg)) {
      debugMsg->str("");
      debugMsg->clear();

      // for readability
      std::sort(nodeIds.begin(), nodeIds.end());

      *debugMsg << "inflightCapureNodes(|";
      std::copy(nodeIds.begin(), nodeIds.end(),
                std::ostream_iterator<NodeId>(*debugMsg, "|"));
      *debugMsg << ")";

      LOGD("rawPipeId(%d) " JOB_PRI " requestFd(%d) %s has nothing to do, "
           "remainingDataCount(%zu)",
            rawPipeId_, JOB_NUM(job.getJobId()), job.getRequestFd(),
            debugMsg->str().c_str(), remainingDataCount);
    }
  }

  // continue to deque the following deque flow if no job is updated
  return { NSCam::toLiteral(EPipeMgr::NO_ERROR), true };
}

/**
 * Dequeue a buffer
 *
 * Dequeue until a buffer returns then fill buffer info to job
 *
 * @param[in] job: a processed job descriptor with buffer fd
 * @return status code
 */
int32_t RawPipe::deque(RawPipeJob& job) {
  CAM_TRACE_NAME("PipeMgr.RP.deque");

  std::lock_guard<std::mutex> _lk(dequeueOpLock_);

  /* invalid when stream is off */
  {
    std::lock_guard<std::mutex> _l(stateLock_);
    if (state_ != RawPipe::State::STREAM_ON &&
        state_ != RawPipe::State::STREAM_ON_WITH_FRAME)
      return -EINVAL;
  }

  auto pipeStream = getBoundPipeStream();
  if (UNLIKELY(!pipeStream)) {
    LOGE("rawPipe(%d) no pipestream or switch to another sensorPipe/rawPipe",
          rawPipeId_);
    return NSCam::toLiteral(EPipeMgr::NO_OPERATION);
  }

  // wait for incoming job
  //
  // the job is filled with the front one of the job queue
  // for a successful wait.
  {
    auto jobStatus = waitForJob(*pipeStream, job);
    if (!jobStatus.first || jobStatus.second != EPipeMgr::NO_ERROR)
      return NSCam::toLiteral(jobStatus.second);
  }

  // TODO(MTK): check if pipestream's job queue contains
  // undone priority node(s); if yes, pass them to priorityDeque()
  // use case 1: contains undone priority node(s) only
  // use case 2: contains undone normal node(s) only
  // use case 3: contains undone priority and normal node(s)

  // return here if
  // 1. the partial updated success and no need to proceed the remaining part or
  // 2. error occurs
  auto [status, needContinue] = priorityDeque(pipeStream, job);
  if (((status == NSCam::toLiteral(EPipeMgr::NO_ERROR)) && !needContinue) ||
      (status < NSCam::toLiteral(EPipeMgr::NO_ERROR)))
    return status;

  // fill in hdrTimeStamp if running in stagger/mstream on afo done
  if (SceneUtil::isHdrScene(scenario_)) {
    struct mtk_cam_hdr_timestamp_info timestamp;
    pipeStream->getHDRtimestampinfo(timestamp);
    job.hdrTimeStamp = ISPVersionAdaptor::toMW(timestamp);
  }

  CAM_TRACE_NAME(!CAM_TRACE_ENABLED()? "" :
      (std::string("req(") + std::to_string(job.requestFd_)
       + ") job(" + std::to_string(JOB_NUM_TOP_HALF(job.jobId_)) + "|" +
       std::to_string(JOB_NUM_BOTTOM_HALF(job.jobId_)) + ")").c_str());

  uint64_t boottime = 0;
  uint64_t monotime = 0;
  std::vector<struct DataInfo> reqNodeList;
  std::vector<struct DataInfo> doneNodeList;
  std::stringstream debugMsg;
  // collect nodeId for debug
  auto nodeIdList = pipemgr_->mLogdEn ?
      std::optional<std::stringstream>{""} : std::nullopt;

  uint64_t *pTimestamp = nullptr;

  auto belongToSMVR = [](NodeId nodeId) {
      return nodeId == NODE_ID_MAIN_STREAM ||
             nodeId == NODE_ID_YUVO_1 ||
             nodeId == NODE_ID_YUVO_2 ||
             nodeId == NODE_ID_YUVO_3 ||
             nodeId == NODE_ID_YUVO_4 ||
             nodeId == NODE_ID_YUVO_5 ||
             nodeId == NODE_ID_DRZS4NO_1 ||
             nodeId == NODE_ID_DRZS4NO_3 ||
             nodeId == NODE_ID_DRZB2NO_1;
  };

  // 2. handle deque
  bool jobDone = false;
  std::vector<NodeId> inflightNodes;
  bool hasInflightNode = false;
  while (!jobDone && state_ == RawPipe::State::STREAM_ON_WITH_FRAME) {
    // 2-1. deque the remaining video node(s)
    // reset stringstream
    debugMsg.str("");
    debugMsg.clear();

    if (nodeIdList) {
      nodeIdList->str("");
      nodeIdList->clear();
    }

    // uint32_t batchBufferAmount = 0;
    for (auto& data : job.node_data) {
        /* collect nodeId for debug */
        if (nodeIdList)
          *nodeIdList << " " << data.channelId << ":" << data.id;

        // the urgent data should be already dequeued successfully
        for (const auto& [nodeId, _1, _2, canBeUndone] : sPriorityNodeIdList) {
          if (data.id != nodeId)
            continue;

          // NOTE: it is possible that RawPipe's state transits to
          // STREAM_OFF_IN_PROGRESS/STREAM_OFF in a middle of deque flow.
          // If so, skip this assertion.
          bool noNeedAssertion =
            canBeUndone || (data.frame_done != BufferState::FRAME_UNDONE);
          {
            CAM_TRACE_NAME("waitStateLock");
            std::lock_guard<std::mutex> _l(stateLock_);
            if (state_ == RawPipe::State::STREAM_OFF_IN_PROGRESS ||
                state_ == RawPipe::State::STREAM_OFF)
              noNeedAssertion = true;
          }

          if (UNLIKELY(!noNeedAssertion)) {
            // dump inflight job queue for job information in detail
            pipeStream->dump();

            CAM_ULOGM_ASSERT(noNeedAssertion,
              "rawPipeID(%d) " JOB_PRI " requestFd(%d) node(%d:%s:%s) "
              "is not dequeued yet, please check it",
              rawPipeId_, JOB_NUM(job.getJobId()), job.getRequestFd(),
              data.id, StringProvider::toString(data.id).c_str(),
              StringProvider::toString(data.frame_done).c_str());
          }

          reqNodeList.push_back(data);
          doneNodeList.push_back(data);

          if (nodeIdList)
            *nodeIdList << "(" <<
              StringProvider::toString(data.frame_done) << ")";

          break;
        }

        auto pipeStream = getBoundPipeStreamLocked();
        if (UNLIKELY(!pipeStream)) {
          LOGE("rawPipe(%d) no pipestream or switch to another sensor",
                rawPipeId_);
          continue;
        }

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

        // NOTE: since a job with batch mode contains multiple same node id,
        // only deque the first one
        if (doneNode != doneNodeList.end())
          continue;

        // deque once
        if (data.frame_done != BufferState::FRAME_UNDONE) {
          if (nodeIdList)
            *nodeIdList << "(" <<
              StringProvider::toString(data.frame_done) << ")";
          continue;
        }

        // start deque
        uint64_t timestamp = 0;
        bool badBuffer = false;
        uint32_t _ = 0;
        status = pipeStream->deque(rawPipeId_, data.id, _,
                                   timestamp, badBuffer);
        if (status < NSCam::toLiteral(EPipeMgr::NO_ERROR)) {
          // deque failed
          debugMsg << " (" << data.id << "," << status << ")";
        } else {
          if (SceneUtil::isM2M(scenario_) || SceneUtil::isODT(scenario_)) {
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
            } else if (data.id == NODE_ID_EXTMETA_STATS_0) {
              // NOTE:
              // 1. NODE_ID_META_STATS_0 provides
              //    external ISP processed RAW timestamp
              // 2. NODE_ID_EXTMETA_STATS_0 provides sensor sof timestamp
              data.timestamp_boot = timestamp;
              boottime = timestamp;
              data.timestamp_mono = data.timestamp_boot;
              LOGV("node(%d:%s) boottime(%" PRIu64 ")",
                data.id, StringProvider::toString(data.id).c_str(),
                boottime * 1000);
            }
          }

          doneNodeList.push_back(data);

          data.frame_done = badBuffer ? FRAME_DONE_ERROR : FRAME_DONE_NO_ERROR;
        }

        if (nodeIdList)
          *nodeIdList << "(" <<
            StringProvider::toString(data.frame_done) << ")";
    }

    LOGW_IF(!debugMsg.str().empty(), "deque failed <id,status> list: %s, "
            "rawPipeId(%d) " JOB_PRI " requestFd(%d) isReleased(%d)",
            debugMsg.str().c_str(), rawPipeId_, JOB_NUM(job.getJobId()),
            job.getRequestFd(),
            !pipemgr_->requestLicenseMgr_->isInInfoSet(job.getRequestFd()));

    // 2-2. deque the remaining video node(s) done,
    //      go to the next one video node
    if (doneNodeList.empty() || doneNodeList.size() != reqNodeList.size())
      continue;

    // 2-3. handle timestamp
    {
      // no check content, duplicate push -> bug
      LOGV("reqNodeList size:%zu doneNodeList size:%zu", reqNodeList.size(),
           doneNodeList.size());

      std::vector<uint64_t> batchBoottime;
      std::vector<uint64_t> batchMonotime;

      // cross reference
      uint32_t timeAssignCnt = 0;
      for (auto& data : job.node_data) {
        // bool isBatchNode = isBatchModeWithTimestamp && belongToSMVR(data.id);
        bool isBatchNode = false;
        LOGV("data.id(%d) boottime(%" PRIu64 ", %s) monotime(%" PRIu64", %s)",
          data.id,
          boottime, boottime > lastFrameBoottime_ ? "OK" : "NG",
          monotime, monotime > lastFrameMonotime_ ? "OK" : "NG");

        if (boottime > 0)
          data.timestamp_boot =
            isBatchNode ? batchBoottime[timeAssignCnt] : boottime;

        if (monotime > 0)
          data.timestamp_mono =
            isBatchNode ?  batchMonotime[timeAssignCnt] : monotime;
      }

      if (boottime > 0)
        lastFrameBoottime_ = boottime;
      if (monotime > 0)
        lastFrameMonotime_ = monotime;

      inflightNodes = std::move(job.getInflightNodeIds());
      hasInflightNode = !inflightNodes.empty();

      LOGD("rawPipeId(%d) " JOB_PRI " requestFd(%d) nodeIds(%s )%s%s",
           rawPipeId_, JOB_NUM(job.getJobId()), job.getRequestFd(),
           nodeIdList ? nodeIdList->str().c_str() : "",
           SceneUtil::isHdrScene(scenario_) ?
           StringProvider::toString(
           ISPVersionAdaptor::toISP(job.hdrTimeStamp)).c_str() : "",
           hasInflightNode ? ", try again" : "");

      // try to recycle request file descriptor only if having no inflight node
      if (LIKELY(!hasInflightNode))
        tryRecycleUsedRequestFd();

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
        if (LIKELY(!hasInflightNode)) {
            pipeStream->deregisterRawPipeJob(job);
            status = NSCam::toLiteral(EPipeMgr::NO_ERROR);
        } else {
          // update job back to PipeStream's job queue and try again
          // if still having inflight node(s)
          pipeStream->deregisterAndRegisterRawPipeJob(job, true);
          status = NSCam::toLiteral(EPipeMgr::AGAIN);
        }
      }
      drainCv_.notify_one();

      jobDone = true;
    }
  }

  // only a fully-dequed job can dump data
  if (status == NSCam::toLiteral(EPipeMgr::NO_ERROR) &&
      pipemgr_->isEnableBufferDump(pipeStream->getEngineType()) &&
      job.regDumpData_ && dataDumping_) {
    if (dequeDataDump(job) != NSCam::toLiteral(EPipeMgr::NO_ERROR)) {
      LOGW("rawPipeId(%d) " JOB_PRI " cannot get data dump",
            rawPipeId_, JOB_NUM(job.getJobId()));
    }
  }

  if (UNLIKELY(status != NSCam::toLiteral(EPipeMgr::AGAIN) && !jobDone)) {
    LOGD("Job not done yet but already stopped, rawPipeId(%d) " JOB_PRI
         " requestFd(%d) nodeIds(%s ) %s",
         rawPipeId_, JOB_NUM(job.getJobId()), job.getRequestFd(),
         nodeIdList ? nodeIdList->str().c_str() : "",
         SceneUtil::isHdrScene(scenario_) ?
         StringProvider::toString(
         ISPVersionAdaptor::toISP(job.hdrTimeStamp)).c_str() : "");
    status = NSCam::toLiteral(EPipeMgr::ERROR);
  }
  return status;
}

void RawPipe::onFirstFrameQueued() {
  haveEnqueuedCv_.notify_all();
  LOGD("rawPipe(%d) address(0x%" PRIxPTR ") haveEnqueuedCv_ notified",
        rawPipeId_, reinterpret_cast<intptr_t>(this));
}

void RawPipe::enqueDataDump(std::string& dumpFile,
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
    dumpJob.dumpFileName_ = dumpFile;
  } else {
    dumpJob.dumpFileName_ = "/data/vendor/raw/camsys_reg" + dumpFileNamePosfix +
                            "_" + std::string(streamonTimeString_);
  }

  dataDumpJobQue_.push_back(dumpJob);
  DLOGD("rawPipeId(%d) finish enqueue dump job(%d) frame(%ld) name(%s)",
         rawPipeId_, static_cast<int32_t>(dumpJob.jobIdx_),
         dumpJob.frameIdx_, dumpJob.dumpFileName_.c_str());
  std::unique_lock<std::mutex> _ddl(dataDumpLock_);
  dataDumpCv_.notify_one();
}

int32_t RawPipe::dequeDataDump(RawPipeJob& job) {
  std::unique_lock<std::mutex> _l(dataDumpMapLock_);
  auto search = dataDumpMap_.find(job.getJobId());
  if (search != dataDumpMap_.end()) {
    int32_t timer = 100;
    while (!dataDumpMapCv_.wait_for(_l, std::chrono::milliseconds(timer),
           [&]{return !search->second.empty();})) {
      std::stringstream msg;
      for (auto it = dataDumpMap_.begin(); it != dataDumpMap_.end(); it++) {
        msg << (uint32_t)it->first << "|" << it->second.size() << " ";
      }
      LOGW("rawPipeId(%d) jobId(%ld) data dump trywait(%d)"
           " dataDumpMap_ jobId|size: %s",
           rawPipeId_, job.getJobId(), timer, msg.str().c_str());
    }
    *job.regDumpData_ = std::move(search->second);
    dataDumpMap_.erase(search->first);
  } else {
    return (int32_t)EPipeMgr::ERROR;
  }
  return (int32_t)EPipeMgr::NO_ERROR;
}

std::string RawPipe::toString(RawPipe::State state) {
  switch (state) {
    case RawPipe::State::INIT:
      return "INIT";
    case RawPipe::State::STREAM_OFF:
      return "STREAM_OFF";
    case RawPipe::State::STREAM_OFF_WITH_FRAME:
      return "STREAM_OFF_WITH_FRAME";
    case RawPipe::State::STREAM_ON:
      return "STREAM_ON";
    case RawPipe::State::STREAM_ON_WITH_FRAME:
      return "STREAM_ON_WITH_FRAME";
    default:
      return "unknown";
  }
}

int32_t RawPipe::dumpStream(std::string& src, DataDumpJob& job) {
  std::ifstream input(src, std::ifstream::binary);
  std::ofstream output(job.dumpFileName_, std::ofstream::binary);

  DLOGD("read(%ld) state:%d,%d,%d,%d,%d", input.gcount(), input.good(),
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
        vData.reserve(length);
        vData.insert(vData.begin(),
              std::istream_iterator<unsigned char>(file),
              std::istream_iterator<unsigned char>());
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

void RawPipe::startDataDump() {
  auto pipeStream = getBoundPipeStreamLocked();
  if (UNLIKELY(!pipeStream)) {
    LOGE("rawPipeId(%d) no pipestream or switch to another sensor", rawPipeId_);
    return;
  }

  std::string dumpCtrlHandle = "/proc/mtk_cam_dbg/" +
                               std::to_string(pipeStream->getEngineId()) +
                               "/ctrl";
  std::string dumpOnCmd = "d:s";

  int openFd = ::open(dumpCtrlHandle.c_str(), O_RDWR, 0660);
  if (openFd < 0) {
    LOGW("open dump handler fail errno(%s)", strerror(errno));
    return;
  }
  FileDescriptor fd(openFd);

  // start dump system
  int ret = ::write(fd.get(), dumpOnCmd.data(), dumpOnCmd.length());
  if (ret < 0 && errno != 0)
    LOGD("switch data dump on errno(%s)", strerror(errno));
}

void RawPipe::stopDataDump() {
  auto pipeStream = getBoundPipeStream();
  if (UNLIKELY(!pipeStream)) {
    LOGE("rawPipeId(%d) no pipestream or switch to another sensor", rawPipeId_);
    return;
  }

  std::string dumpCtrlHandle = "/proc/mtk_cam_dbg/" +
                               std::to_string(pipeStream->getEngineId()) +
                               "/ctrl";
  std::string dumpOffCmd = "d:e";

  int openFd = ::open(dumpCtrlHandle.c_str(), O_RDWR, 0660);
  if (openFd < 0) {
    LOGW("open dump handler fail errno(%s)", strerror(errno));
    return;
  }
  FileDescriptor fd(openFd);

  // stop dump system
  int ret = ::write(fd.get(), dumpOffCmd.data(), dumpOffCmd.length());
  if (ret < 0 && errno != 0)
    LOGW("switch data dump off errno(%s)", strerror(errno));
}

void RawPipe::dataDumpHandler() {
  LOGD("dataDumpHandler run: rawPipeId(%d) dump timemark:%s",
        rawPipeId_, pipemgr_->CurrentTimeUsec(streamonTimeString_));

  auto pipeStream = getBoundPipeStream();
  if (UNLIKELY(!pipeStream)) {
    LOGE("rawPipeId(%d) no pipestream or switch to another sensor", rawPipeId_);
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
  dataDumping_ = true;

  int openFd = ::open(dumpCtrlHandle.c_str(), O_RDWR, 0660);
  if (openFd < 0) {
    LOGW("open dump handler fail errno(%s)", strerror(errno));
    dataDumping_ = false;
    return;
  }
  FileDescriptor fd(openFd);

  while (dataDumping_ && (state_ == RawPipe::State::STREAM_ON ||
                          state_ == RawPipe::State::STREAM_ON_WITH_FRAME)) {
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
        LOGW("invalid data dump frameidx:%" PRId64 " errno:%s",
             dumpJob.frameIdx_,
             strerror(errno));
        ::write(fd.get(), readEndCmd.data(), readEndCmd.length());
        dataDumpJobQue_.pop_front();
        errno = 0;
        continue;
      }
      // write to dump file path
      dumpStream(dumpDataHandle, dumpJob);
      LOGD("rawPipeId(%d) finish dump job(%d) frame(%ld) name(%s)",
            rawPipeId_, static_cast<int32_t>(dumpJob.jobIdx_),
            dumpJob.frameIdx_, dumpJob.dumpFileName_.c_str());

      // stop read
      ::write(fd.get(), readEndCmd.data(), readEndCmd.length());
      dataDumpJobQue_.pop_front();
    } else {
      std::unique_lock<std::mutex> _ddl(dataDumpLock_);
      dataDumpCv_.wait(_ddl);
    }
  }

  stopDataDump();
  LOGD("dataDumpHandler stop: rawPipeId(%d)", rawPipeId_);

  if (!dataDumpJobQue_.empty())
    dataDumpJobQue_.clear();
}

/**
 * Try to recycle unused request fd
 *
 * @param[in] requestFd: the request fd attpemting to recycle
 */
void RawPipe::tryRecycle(int32_t requestFd) {
  auto status = pipemgr_->recycle(requestFd);
  if (status == EPipeMgr::NO_ERROR)
    return;

  switch (status) {
    case EPipeMgr::NO_OPERATION:
      LOGW("do nothing since requestFd(%d) is still held by user",
       requestFd);
      break;
    default:
      LOGE("recycle requestFd(%d) failed", requestFd);
  }
}

/**
 * Try to recycle an used request fd if exists
 */
void RawPipe::tryRecycleUsedRequestFd() {
  int32_t usedRequestFd = -1;

  {
    std::lock_guard<std::mutex> _l(usedRequestFdsLock_);
    // lazy recycling mechanism that miminizes the frame sync
    // performance impact caused by a shared request file descriptor
    // among RawPipe instances
    const auto accumulatedUsedFds = usedRequestFds_.size();
    if (accumulatedUsedFds > RawPipe::kMinimumUsedRequestRequestFds) {
      usedRequestFd = usedRequestFds_.front();
      usedRequestFds_.pop_front();
    }
  }

  if (usedRequestFd != -1)
    tryRecycle(usedRequestFd);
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
int32_t RawPipe::queryCoreInputSize(uint32_t& width, uint32_t& height) {
  int32_t status = (int32_t)EPipeMgr::NO_ERROR;

  NSCam::MSize coreInputSize;

  auto it = pipemgr_->rawPipeCoreInputSizePool_.find(rawPipeId_);
  if (it != pipemgr_->rawPipeCoreInputSizePool_.end()) {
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
int32_t RawPipe::queryPixelMode(uint32_t& pixelMode) {
  int32_t status = (int32_t)EPipeMgr::NO_ERROR;

  pixelMode = 1;

  return status;
}

void RawPipe::onJobAvailable() {
  dequeueCv_.notify_one();
}

std::unique_ptr<IRequestLicense> RawPipe::acquire() {
  return pipemgr_->acquire();
}

std::unique_ptr<IRequestLicense> RawPipe::duplicate(int32_t availableFd) {
  return pipemgr_->duplicate(availableFd);
}

void RawPipe::release(std::unique_ptr<IRequestLicense>&& reqLicense,
                         bool synchronous, bool verbose) {
  pipemgr_->release(std::move(reqLicense), synchronous, verbose);
}

void RawPipe::setBoundPipeStream(
    std::shared_ptr<PipeStream> boundPipeStream) {
  std::lock_guard<std::shared_mutex> _l(pipeStreamLock_);
  pipeStream_ = boundPipeStream;
}

std::shared_ptr<PipeStream> RawPipe::getBoundPipeStream() {
  std::shared_lock<std::shared_mutex> _l(pipeStreamLock_);
  return getBoundPipeStreamLocked();
}

std::shared_ptr<PipeStream> RawPipe::getBoundPipeStreamLocked() {
  return pipeStream_;
}

void RawPipe::setScenario(const struct mtk_cam_scen& scen) {
  std::lock_guard<std::mutex> _l(scenLock_);
  scenario_ = scen;
}

void RawPipe::queryTimestamp(uint64_t& boottime, uint64_t& monotime,
                             uint64_t*& pTimestamp, DataInfo& data,
                             const uint64_t timestamp) {
  if (SceneUtil::isM2M(scenario_) || SceneUtil::isODT(scenario_)) {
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
    } else if (data.id == NODE_ID_EXTMETA_STATS_0) {
      // NOTE:
      // 1. NODE_ID_META_STATS_0 provides
      //    external ISP processed RAW timestamp
      // 2. NODE_ID_EXTMETA_STATS_0 provides sensor sof timestamp
      data.timestamp_boot = timestamp;
      boottime = timestamp;
      data.timestamp_mono = data.timestamp_boot;
      LOGV("node(%d:%s) boottime(%" PRIu64 ")",
        data.id, StringProvider::toString(data.id).c_str(),
        boottime * 1000);
    }
  }
}

bool RawPipe::PipeJobQue::get(int64_t reqJobId,
                                 PipeJob& reqJob,
                                 bool first) {
  std::lock_guard<std::mutex> _l(queLock_);

  if (que_.empty()) {
    LOGW("There is no in-flight job in PipeJobQue, do nothing");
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
    DLOGD("PipeJobQue ReqJobId(%" PRId64 ")", reqJob.getJobId());
  } else {
    LOGW("cannot find ReqJobId(%" PRId64 ") in PipeJobQue", reqJob.getJobId());
  }

  return true;
}

void RawPipe::PipeJobQue::add(PipeJob const& reqJob) {
  std::lock_guard<std::mutex> _l(queLock_);
  LOGV("PipeJobQue add ReqJobId(%" PRId64 ")", reqJob.getJobId());
  que_.push_back(reqJob);
}

void RawPipe::PipeJobQue::del(int64_t reqJobId) {
  std::lock_guard<std::mutex> _l(queLock_);
  LOGV("PipeJobQue del ReqJobId(%ld)", reqJobId);
  for (auto it = que_.begin(); it != que_.end(); it++) {
    if (it->getJobId() == reqJobId) {
      que_.erase(it);
      break;
    }
  }
}

int32_t RawPipe::PipeJobQue::size() {
  std::lock_guard<std::mutex> _l(queLock_);
  return que_.size();
}

RawPipe::EventAvailableListenerImpl::EventAvailableListenerImpl(
  RawPipe& parent)
  : parent_(parent) {}

void RawPipe::EventAvailableListenerImpl::onFrameSync(
  const SofEvent& event) {
  LOGW("RawPipe(%d) receive frame sync event", parent_.rawPipeId_);
}

void RawPipe::EventAvailableListenerImpl::onRequestDrained(
  uint64_t timestamp) {
  LOGW("RawPipe(%d) receive request drained event", parent_.rawPipeId_);
}

void RawPipe::EventAvailableListenerImpl::onEndOfStream() {
  LOGD("RawPipe(%d) receive EOS event", parent_.rawPipeId_);
}

void RawPipe::EventAvailableListenerImpl::onEsdRecovery() {
  LOGW("RawPipe(%d) receive ESD recovery event", parent_.rawPipeId_);
}

void RawPipe::EventAvailableListenerImpl::onSensorTriggered(
  const mtk_cam_event_sensor_trigger& event) {
  LOGW("RawPipe(%d) receive sensor triggered event", parent_.rawPipeId_);
}

void RawPipe::EventAvailableListenerImpl::onExtIspCamsysReady() {
  LOGW("RawPipe(%d) receive external camsys ready event", parent_.rawPipeId_);
}

void RawPipe::EventAvailableListenerImpl::onRequestDumped(
  const v4l2_event_frame_sync& frameSync) {
  if (!parent_.pipemgr_->mIsBufferDumpEnable)
    return;

  CAM_TRACE_NAME("req_dumped");

  RawPipeJob job;
  bool gotJob = parent_.dumpJobQue_.get(0, job, true);

  if (gotJob) {
    LOGD("rawPipeId(%d) V4L2_EVENT_REQUEST_DUMPED, " \
         "jobId(%d) frame_seq(%u)",
         parent_.rawPipeId_, static_cast<int32_t>(job.getJobId()),
         frameSync.frame_sequence);
    parent_.enqueDataDump(job.regDumpName_, job.getJobId(),
                  frameSync.frame_sequence);
    parent_.dumpJobQue_.del(job.getJobId());
  }
}

void RawPipe::DequeListenerImpl::deque(
  std::vector<AvailableNode>& availableNodes) {
  RawPipeJob job;
  auto pipeStream = parent_.getBoundPipeStream();
  if (UNLIKELY(!pipeStream)) {
    LOGW("rawPipeId(%d) no pipestream or switch to another sensor",
         parent_.rawPipeId_);
    return;
  }

  // consider available nodes cross job
  while (!availableNodes.empty()) {
    // 1. update RawPipeJob
    // get job from main pipestream job queue
    pipeStream->getInflightRawPipeJob(parent_.rawPipeId_, availableNodes, job);
    job.pollCounts++;

    auto nodeIdList = parent_.pipemgr_->mLogdEn ?
      std::optional<std::stringstream>{""} : std::nullopt;
    if (nodeIdList) {
      nodeIdList->str("");
      nodeIdList->clear();
    }

    // query frame header timestamp for base timestamp
    uint64_t boottime = 0;
    uint64_t monotime = 0;
    uint64_t *pTimestamp = nullptr;
    bool jobFail = false;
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

    uint32_t timeAssignCnt = 0;
    bool jobDone = true;
    for (auto& data : job.node_data) {
      DLOGD("data.id(%d) boottime(%" PRIu64 ", %s) monotime(%" PRIu64", %s) "
            "done(%s)", data.id,
            boottime, boottime > parent_.lastFrameBoottime_ ? "OK" : "NG",
            monotime, monotime > parent_.lastFrameMonotime_ ? "OK" : "NG",
            StringProvider::toString(data.frame_done).c_str());
      if (boottime > 0)
        data.timestamp_boot = boottime;
      if (monotime > 0)
        data.timestamp_mono = monotime;

      jobDone &=
        (data.frame_done == BufferState::FRAME_UNDONE ? false : true);

      if (nodeIdList) {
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
        struct mtk_cam_hdr_timestamp_info timestamp;
        pipeStream->getHDRtimestampinfo(timestamp);
        job.hdrTimeStamp = ISPVersionAdaptor::toMW(timestamp);
      }

      parent_.tryRecycleUsedRequestFd();

      {
        std::lock_guard<std::mutex> _m(parent_.drainLock_);
        pipeStream->deregisterRawPipeJob(job);
      }
      parent_.drainCv_.notify_one();

      if (parent_.pipemgr_->isEnableBufferDump(pipeStream->getEngineType()) &&
          job.regDumpData_ && parent_.dataDumping_ && jobDone) {
        if (parent_.dequeDataDump(job) !=
            NSCam::toLiteral(EPipeMgr::NO_ERROR)) {
          LOGW("rawPipeId(%d) " JOB_PRI " cannot get data dump",
          parent_.rawPipeId_, JOB_NUM(job.getJobId()));
        }
      }
    } else {
      auto status = pipeStream->updateInflightJob(job);
      if (status < NSCam::toLiteral(EPipeMgr::NO_ERROR))
        pipeStream->dumpRawPipeJobQueue();
    }

    if (jobDone || jobFail || DynamicLog::level() > 0) {
      LOGD("rawPipeId(%d) " JOB_PRI " requestFd(%d) state(%s) nodeIds(%s )%s",
          parent_.rawPipeId_, JOB_NUM(job.getJobId()), job.getRequestFd(),
          StringProvider::toString(job.job_state).c_str(),
          nodeIdList ? nodeIdList->str().c_str() : "",
          SceneUtil::isHdrScene(parent_.scenario_) ?
          StringProvider::toString(
          ISPVersionAdaptor::toISP(job.hdrTimeStamp)).c_str() : "");
    }

    {
      std::lock_guard<std::mutex> _l(parent_.jobListenerLock_);
      if (LIKELY(parent_.jobListener_))
        parent_.jobListener_->deque(job);
    }
  }
}

void RawPipe::DequeListenerImpl::dropAll() {
  auto pipeStream = parent_.getBoundPipeStream();
  if (UNLIKELY(!pipeStream)) {
    LOGW("rawPipeId(%d) no pipestream or switch to another sensor",
         parent_.rawPipeId_);
    return;
  }
  while (pipeStream->hasFrontRawPipeJob(parent_.rawPipeId_)) {
    auto[job, hasFrontJob] = pipeStream->frontRawPipeJob(parent_.rawPipeId_);
    job.job_state = JobState::JOB_ERR;

    parent_.tryRecycleUsedRequestFd();

    {
      std::lock_guard<std::mutex> _m(parent_.drainLock_);
      pipeStream->deregisterRawPipeJob(job);
    }
    parent_.drainCv_.notify_one();

    LOGD("rawPipeId(%d) " JOB_PRI " requestFd(%d) state(%s)",
        parent_.rawPipeId_, JOB_NUM(job.getJobId()), job.getRequestFd(),
        StringProvider::toString(job.job_state).c_str());

    {
      std::lock_guard<std::mutex> _l(parent_.jobListenerLock_);
      if (LIKELY(parent_.jobListener_))
        parent_.jobListener_->deque(job);
    }
  }
}

}  // namespace isp7
}  // namespace pipemgr
}  // namespace camsys
}  // namespace NSCam
