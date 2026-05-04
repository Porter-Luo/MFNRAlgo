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

#include <video/mtk_camera-v4l2-controls-7sp.h>
#include <video/mtk_camera-videodev2.h>

#include <internal/mtkcam-core/hw/camsys/pipe_mgr/utils/Log.h>
#include <internal/mtkcam-core/hw/camsys/pipe_mgr/isp7sp/PipeMgr.h>
#include <internal/mtkcam-core/hw/camsys/pipe_mgr/isp7sp/RawPipe.h>
#include <internal/mtkcam-core/hw/camsys/pipe_mgr/isp7sp/StringProvider.h>
#include <internal/mtkcam-core/hw/camsys/pipe_mgr/isp7sp/PipeStream.h>
#include <internal/mtkcam-core/hw/camsys/pipe_mgr/isp7sp/RequestLicenseMgr.h>
#include <internal/mtkcam-core/hw/camsys/pipe_mgr/isp7sp/ISPVersionAdaptor.h>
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
#include <cstdint>

#include "mc/MediaEntity.h"  // TODO(MTK): define mc header library

CAM_ULOG_DECLARE_MODULE_ID(MOD_PIPEMGR_BASIC)

namespace NSCam {
namespace camsys {
namespace pipemgr {
namespace isp7 {

using ::NSCam::utils::sys::FileDescriptor;

static inline std::string FormatToString(int32_t format) {
  return std::string(reinterpret_cast<char*>(&format), 4);
}

RawPipe::RawPipe(uint32_t const& rawPipeId,
                std::shared_ptr<PipeMgr> pipeMgr)
    : rawPipeId_(rawPipeId),
      pipemgr_(pipeMgr),
      state_(RawPipe::State::INIT),
      lastFrameBoottime_(0),
      lastFrameMonotime_(0) {
  ::memset(&scenario_, 0, sizeof(scenario_));
}

RawPipe::RawPipe(RawPipe&& rawPipe)
    : rawPipeId_(rawPipe.rawPipeId_),
      pipemgr_(std::move(rawPipe.pipemgr_)),
      state_(RawPipe::State::INIT),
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
      if (pipeStream->hasRawPipeJob(rawPipeId_)) {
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
    // no need to query APU info, set APU info to nullptr (use default value)
    status = setApuInfo(nullptr, job, request_fd);
    if (status != (int32_t)EPipeMgr::NO_ERROR)
      LOGE("rawId(%d) set APU info fail", rawPipeId_);
  } else if (job.apuPath == APUPath::APU_FRAME_MODE) {
    // no need to query APU info, set APU info to nullptr (use default value)
    status = setApuInfo(nullptr, job, request_fd);
    if (status != (int32_t)EPipeMgr::NO_ERROR)
      LOGE("rawId(%d) set APU info fail", rawPipeId_);
  } else {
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
  BufFdArray buffd {-1, -1, -1};
  uint32_t _;

  /**
   * For multi-exposure/batch image node data,
   * same node data will be listed side by side.
   */
  for (DataInfo const& data : job.node_data) {
      status = NSCam::toLiteral(EPipeMgr::NO_ERROR);
      nodeIdList << " " << data.id;

      auto setFormatIfChanged = [&data, this](const auto& entity) {
        // Set sensor mbus code according to Bayer order of rawi image
        // format. Note that we adopt MEDIA_BUS_FMT_Sxxxx12_1X12 series
        // as it is only a temporary solution.
        auto bayerOrderToMbusCode = [](
            ESensorColorArrangement bayerOrder,
            struct v4l2_subdev_format& format) {
          switch (bayerOrder) {
            case ESensorColorArrangement::eSensorColorArrangement_BAYER_BGGR: {
              format.format.code = MEDIA_BUS_FMT_SBGGR12_1X12;
              break;
            }
            case ESensorColorArrangement::eSensorColorArrangement_BAYER_GBRG: {
              format.format.code = MEDIA_BUS_FMT_SGBRG12_1X12;
              break;
            }
            case ESensorColorArrangement::eSensorColorArrangement_BAYER_GRBG: {
              format.format.code = MEDIA_BUS_FMT_SGRBG12_1X12;
              break;
            }
            case ESensorColorArrangement::eSensorColorArrangement_BAYER_RGGB: {
              format.format.code = MEDIA_BUS_FMT_SRGGB12_1X12;
              break;
            }
            default: {
              LOGE("Unrecognizable Bayer order");
              break;
            }
          }
        };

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

          if (UNLIKELY(pixelFormat != fmt.PixelFormat() ||
              imageSize.w != fmt.Width() || imageSize.h != fmt.Height() ||
              imgBuf->getBufStridesInBytes(0) != fmt.BytesPerLine(0))) {
            LOGD_P("enque", "NodeId(%d=%s) change image format from %s to "
                "fourcc:%s wxh:%dx%d bpl:%zu imgBuf{ fmt:0x%x colorArr:0x%x }",
                data.id, StringProvider::toString(data.id).c_str(),
                fmt.Msg().c_str(), V4L2Format::toString(pixelFormat).c_str(),
                imageSize.w, imageSize.h, imgBuf->getBufStridesInBytes(0),
                imgBuf->getImgFormat(), imgBuf->getColorArrangement());

            if (data.id == NODE_ID_RAWI_2) {
              struct v4l2_subdev_format format;

              format.pad = MTK_RAW_RAWI_2_IN;
              format.which = V4L2_SUBDEV_FORMAT_ACTIVE;
              format.format.width = imageSize.w;
              format.format.height = imageSize.h;
              format.format.field = V4L2_FIELD_NONE;
              CAM_ULOGM_ASSERT(
                pipemgr_->isBayerFormat(imgBuf->getImgFormat() << 2),
                "rawi under m2m flow get non Bayer format(%s)",
                FormatToString(pixelFormat).c_str());
              ESensorColorArrangement bayerOrder =
                static_cast<ESensorColorArrangement>(
                  imgBuf->getColorArrangement());
              bayerOrderToMbusCode(bayerOrder, format);

              pipemgr_->setFormat(getBoundPipeStreamLocked()->getEngine(),
                                  format);
            }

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

      switch (data.id) {
        case NODE_ID_MAIN_STREAM:
        case NODE_ID_PURE_RAW: {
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

            if (buffd[0] == -1)
              buffd[0] = data.img_buf->getFD(0);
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

            if (buffd[0] == -1)
              buffd[0] = data.img_buf->getFD(0);
          }
          if (data.img_buf) {
            auto mediaEntity = pipeStream->getStream(data.id);
            setFormatIfChanged(mediaEntity);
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
              data.id == NODE_ID_YUVO_5 || data.id == NODE_ID_DRZS4NO_3) {
            if (data.img_buf) {
              setFormatIfChanged(mediaEntity);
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
          if (buffd[0] > 0 && data.img_buf &&
              buffd[0] != data.img_buf->getFD(0)) {
            LOGE("vhdr node(%d) buffd(%d) img_buf fd(%d) not use same blob !!!",
                data.id, buffd[0], data.img_buf->getFD(0));
            return -1;
          }
          multiExposureDataHandleCnt = 0;
          if (status == (int32_t)EPipeMgr::NO_ERROR) {
            if (data.img_buf == nullptr)
              buffd[0] = data.fd;
            status = pipeStream->enque(license->getFD(), rawPipeId_,
                                        data.id, buffd, _);
            if (status == (int32_t)EPipeMgr::NO_ERROR) {
              enque_node_cnt++;
            } else {
              LOGE("enque fail");
              return status;
            }
            buffd[0] = -1;
          }
        }
      } else {
        if (status == (int32_t)EPipeMgr::NO_ERROR) {
          buffd[0] = data.img_buf ? data.img_buf->getFD(0) : data.fd;
          status = pipeStream->enque(license->getFD(), rawPipeId_,
                                      data.id, buffd, _);
          if (status == (int32_t)EPipeMgr::NO_ERROR) {
            enque_node_cnt++;
          } else {
            LOGE("enque fail");
            return status;
          }
          buffd[0] = -1;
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
         "portSelAPU{in(%u), out(%u)}, apuToken(%ld), apuPath(%s)",
        rawPipeId_, JOB_NUM(job.getJobId()), job.getRequestFd(),
        nodeIdList.str().c_str(), static_cast<uint32_t>(job.port_selector),
        static_cast<uint32_t>(job.APU_port_selector_in),
        static_cast<uint32_t>(job.APU_port_selector_out),
        job.apuToken, StringProvider::toString(job.apuPath).c_str());
  }

  if (pipeStream &&
      pipemgr_->isEnableBufferDump(pipeStream->getEngineType()) &&
      dataDumping_.load(std::memory_order_acquire)) {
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

  pipeStream->registerRawPipeJob(job);

  pipemgr_->release(std::move(license), false, true);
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
int32_t RawPipe::deque([[maybe_unused]] RawPipeJob& job) {
  return 0;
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
           [&]{return !search->second.empty() ||
                      !dataDumping_.load(std::memory_order_acquire);})) {
      std::stringstream msg;
      for (auto it = dataDumpMap_.begin(); it != dataDumpMap_.end(); it++) {
        msg << (uint32_t)it->first << "|" << it->second.size() << " ";
      }
      LOGW("rawPipeId(%d) jobId(%ld) data dump trywait(%d)"
           " dataDumpMap_ jobId|size: %s",
           rawPipeId_, job.getJobId(), timer, msg.str().c_str());
    }
    if (!dataDumping_.load(std::memory_order_acquire)) {
      LOGW("rawPipeId(%d) jobId(%" PRId64 ") dump fail due to rawPipe"
           " has stopped.", rawPipeId_, job.getJobId());
      return (int32_t)EPipeMgr::ERROR;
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
  dataDumping_.store(true, std::memory_order_release);

  int openFd = ::open(dumpCtrlHandle.c_str(), O_RDWR, 0660);
  if (openFd < 0) {
    LOGW("open dump handler fail errno(%s)", strerror(errno));
    dataDumping_.store(false, std::memory_order_release);
    return;
  }
  FileDescriptor fd(openFd);

  while (dataDumping_.load(std::memory_order_acquire) &&
         (state_ == RawPipe::State::STREAM_ON ||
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
      dataDumpCv_.wait(_ddl,
        [&]{return !dataDumpJobQue_.empty() ||
                   !dataDumping_.load(std::memory_order_acquire);});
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
  } else {
    LOGW("rawPipe(%u) receive V4L2_EVENT_REQUEST_DUMPED "
         "but fail to get job.", parent_.rawPipeId_);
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
        struct mtk_cam_hdr_timestamp_info timestamp = {};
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
          parent_.dataDumping_.load(std::memory_order_acquire) &&
          job.regDumpData_ && jobDone ) {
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
