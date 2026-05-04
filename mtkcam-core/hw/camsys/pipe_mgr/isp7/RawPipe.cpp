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
#include <internal/mtkcam-core/hw/camsys/pipe_mgr/isp7/PipeMgr.h>
#include <internal/mtkcam-core/hw/camsys/pipe_mgr/isp7/RawPipe.h>
#include <internal/mtkcam-core/hw/camsys/pipe_mgr/isp7/StringProvider.h>
#include <internal/mtkcam-core/hw/camsys/pipe_mgr/isp7/PipeStream.h>
#include <internal/mtkcam-core/hw/camsys/pipe_mgr/isp7/RequestLicenseMgr.h>
#include <mtkcam-core/hw/camsys/pipe_mgr/isp7/IRequestLicense.h>
#include <mtkcam-core/utils/Compiler.h>
#include <mtkcam-interfaces/utils/imgbuf/IImageBuffer.h>
#include <mtkcam-interfaces/utils/std/TypeTraits.h>
#include <mtkcam-interfaces/utils/std/Trace.h>
#include <mtkcam-interfaces/utils/sys/FileDescriptor.h>
#include <mtkcam-interfaces/perfCtrl/ICam3PerfCtrl.h>

#include <map>
#include <memory>
#include <tuple>
#include <vector>
#include <utility>
#include <sstream>
#include <string>

#include "mc/MediaEntity.h"  // TODO(MTK): define mc header library

CAM_ULOG_DECLARE_MODULE_ID(MOD_PIPEMGR_BASIC)

namespace NSCam {
namespace camsys {
namespace pipemgr {
namespace isp7 {

using ::NSCam::utils::sys::FileDescriptor;

RawPipe::RawPipe(uint32_t const& rawPipeId,
                std::shared_ptr<PipeMgr> pipeMgr)
    : rawPipeId_(rawPipeId),
      pipemgr_(pipeMgr),
      state_(RawPipe::State::INIT),
      eventLooping_(false),
      dataDumping_(false),
      lastFrameBoottime_(0),
      lastFrameMonotime_(0) {}

RawPipe::RawPipe(RawPipe&& rawPipe)
    : rawPipeId_(rawPipe.rawPipeId_),
      pipemgr_(std::move(rawPipe.pipemgr_)),
      state_(RawPipe::State::INIT),
      eventLooping_(false),
      dataDumping_(false),
      lastFrameBoottime_(0),
      lastFrameMonotime_(0) {}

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

  std::lock_guard<std::mutex> _l(pipeStreamLock_);
  int32_t status = NSCam::toLiteral(EPipeMgr::NO_ERROR);
  if (pipemgr_->mIsBufferDumpEnable &&
      (pipeStream_ && pipeStream_->getEngineType() == EngineType::RAW))
    startDataDump();

  status = pipemgr_->startRawPipe(rawPipeId_);

  {
    std::lock_guard<std::mutex> _l(stateLock_);
    if (status == NSCam::toLiteral(EPipeMgr::NO_ERROR) ||
        (pipeStream_ && pipeStream_->isActive())) {
      if (state_ == RawPipe::State::INIT ||
          state_ == RawPipe::State::STREAM_OFF)
        state_ = RawPipe::State::STREAM_ON;
      else if (state_ == RawPipe::State::STREAM_OFF_WITH_FRAME)
        state_ = RawPipe::State::STREAM_ON_WITH_FRAME;
    }

    eventThread_ = std::thread([this]() { eventLoop(); });

    if (pipemgr_->mIsBufferDumpEnable) {
      dataDumpThread_ = std::thread([this]() { dataDumpHandler(); });
      LOGD("dump timemark:%s", pipemgr_->CurrentTimeUsec(streamonTimeString_));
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

  pipemgr_->requestLicenseMgr_->clearTracking(
      RequestLicenseMgr::SOURCE_RAW | rawPipeId_);
  status = pipemgr_->stopRawPipe(rawPipeId_, SP_STREAM_OFF, opt);
  status = pipemgr_->stopRawPipe(rawPipeId_, SP_UNBIND, opt);

  {
    // TODO(MTK): should we return here if not sastifying the state transition?
    std::lock_guard<std::mutex> _l(stateLock_);
    if (state_ == RawPipe::State::STREAM_ON ||
        state_ == RawPipe::State::STREAM_ON_WITH_FRAME) {
      state_ = RawPipe::State::STREAM_OFF;
    }

    eventLooping_ = false;
    dataDumping_ = false;
    dequeueCv_.notify_all();
    dataDumpCv_.notify_all();

    /* clean job queue */
    LOGD("clean job start");
    bool gotJob = false;

    do {
      PipeJob pipeJob;
      gotJob = requestJobQue_.get(0, pipeJob, true);
      if (gotJob) {
        if (pipeJob.getRequestFd() > 0)
          tryRecycle(pipeJob.getRequestFd());

        requestJobQue_.del(pipeJob.getJobId());
      }
    } while (gotJob);

    do {
      PipeJob pipeJob;
      gotJob = dumpJobQue_.get(0, pipeJob, true);
      if (gotJob)
        dumpJobQue_.del(pipeJob.getJobId());
    } while (gotJob);

    if (eventThread_.joinable())
      eventThread_.join();

    if (dataDumpThread_.joinable())
      dataDumpThread_.join();

    LOGD("clean job end");
  }

  return status;
}

int32_t RawPipe::drain() {
  // no implementation in ISP7
  return NSCam::toLiteral(EPipeMgr::NO_ERROR);
}

int32_t RawPipe::waitUntilDrain() {
  // no implementation in ISP7
  return NSCam::toLiteral(EPipeMgr::NO_ERROR);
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

  std::scoped_lock _lk(enqueueOpLock_, pipeStreamLock_);

  if (!pipeStream_) {
    LOGE("rawpipe:%d no pipestream", rawPipeId_);
    return NSCam::toLiteral(EPipeMgr::NO_OPERATION);
  }

  int32_t status = (int32_t)EPipeMgr::NO_ERROR;
  int32_t request_fd = -1;

  if (license)
    request_fd = license->getFD();

  int32_t sensorCtrlRequestFd = request_fd;

  std::stringstream nodeIdList;
  std::shared_ptr<PipeStream> pipeStream;

  job.rawpipeid_ = rawPipeId_;

  if (pipeStream_->getEngineType() == EngineType::RAW) {
    SensorControl control;

    control.id = V4L2_CID_MTK_CAM_SYNC_ID;
    control.value = job.syncId_;
    control.request_fd = request_fd;

    status =
        pipemgr_->setControl(pipeStream_->getEngine(), control, false, false);

    if (status != (int32_t)EPipeMgr::NO_ERROR)
      return status;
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
        auto mediaEntity = pipeStream_->getStream(data.id);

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
              fmt.SetRequestFd(request_fd);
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
        auto mediaEntity = pipeStream_->getStream(data.id);
        if (!mediaEntity) {
          CAM_ULOGM_ASSERT(false,
                          "invalid media entity of node(%s), please check it",
                          StringProvider::toString(data.id).c_str());
        }

        multiExposureNode = false;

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
      case NODE_ID_DRZS4NO_3:
      case NODE_ID_RZH1N2TO_1:
      case NODE_ID_RZH1N2TO_3: {
        auto mediaEntity = pipeStream_->getStream(data.id);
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
        crop.reserved[0] = request_fd;

        pipemgr_->setCrop(mediaEntity, crop);
        break;
      }
      case NODE_ID_META_STATS_CFG:
      case NODE_ID_META_STATS_0:
      case NODE_ID_META_STATS_1:
      case NODE_ID_META_STATS_2:
        multiExposureNode = false;
        break;
      case NODE_ID_SV_MAIN_STREAM:
        multiExposureNode = false;
        break;
      default:
        LOGW("try to enque unsupported node:%d", data.id);
        status = -1;
        break;
    }

    pipeStream = pipeStream_;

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
    LOGD("sensorID(%d) " JOB_PRI " requestFd(%d) nodeIDs(%s )",
        rawPipeId_, JOB_NUM(job.getJobId()), job.getRequestFd(),
        nodeIdList.str().c_str());
  }

  requestJobQue_.add(job);
  if (pipemgr_->mIsBufferDumpEnable)
    dumpJobQue_.add(job);

  {
    std::lock_guard<std::mutex> _l(stateLock_);
    if (state_ == RawPipe::State::INIT ||
        state_ == RawPipe::State::STREAM_OFF)
      state_ = RawPipe::State::STREAM_OFF_WITH_FRAME;
    else if (state_ == RawPipe::State::STREAM_ON)
      state_ = RawPipe::State::STREAM_ON_WITH_FRAME;
  }

  std::unique_lock<std::mutex> _l(dequeueLock_);
  dequeueCv_.notify_one();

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
int32_t RawPipe::deque(RawPipeJob& job) {
  CAM_TRACE_NAME("PipeMgr.RP.deque");

  std::lock_guard<std::mutex> _lk(dequeueOpLock_);

  int64_t status = NSCam::toLiteral(EPipeMgr::NO_ERROR);
  int32_t resultStatus = NSCam::toLiteral(EPipeMgr::NO_ERROR);
  bool gotJob = false;
  std::stringstream nodeIdList;
  std::stringstream debugMsg;
  std::shared_ptr<PipeStream> pipeStream;

  /* invalid when stream is off */
  if (state_ != RawPipe::State::STREAM_ON &&
      state_ != RawPipe::State::STREAM_ON_WITH_FRAME)
    return -EINVAL;

  if (!pipeStream_) {
    LOGE("sensor:%d no pipestream or switch to another sensor", rawPipeId_);
    return NSCam::toLiteral(EPipeMgr::NO_OPERATION);
  }

  /* loop until job is de-queued */
  while (!gotJob && (state_ == RawPipe::State::STREAM_ON ||
                     state_ == RawPipe::State::STREAM_ON_WITH_FRAME)) {
    // get the first job
    gotJob = requestJobQue_.get(0, job, true);

    if (gotJob && job.rawpipeid_ == rawPipeId_) {
      uint64_t boottime = 0;
      uint64_t monotime = 0;
      std::vector<uint64_t> batchBoottime;
      std::vector<uint64_t> batchMonotime;
      int32_t reqMask = 0;
      int32_t doneNodeMask = 0;

      bool jobDone = false;

      while (!jobDone && state_ == RawPipe::State::STREAM_ON_WITH_FRAME) {
        uint32_t sequence;

        // reset stringstream
        debugMsg.str("");
        debugMsg.clear();
        nodeIdList.str("");
        nodeIdList.clear();

        for (auto& data : job.node_data) {
          pipeStream = pipeStream_;

          /* collect nodeId for debug */
          nodeIdList << " " << data.id;

          /* collect request node mask */
          if (!(reqMask & 1 << data.id))
            reqMask = reqMask | 1 << data.id;

          /* deque only undone node */
          if (!(doneNodeMask & 1 << data.id) && pipeStream) {
            uint32_t _;
            uint64_t timestamp;
            bool badBuffer;
            status = pipeStream->deque(rawPipeId_, data.id, _,
                                        timestamp, badBuffer);
            if (status < (int32_t)EPipeMgr::NO_ERROR) {
              // deque failed
              debugMsg << " (" << data.id << "," << status << ")";
            } else {
              if (data.id == NODE_ID_META_STATS_1) {
                // TODO(MTK): return -EAGAIN if partial DMA done only
                // e.g. AF. return -EAGAIN;
              }

              /* mono time from meta cfg input, boot time from other output */
              /* fill both type of timestamp the same with existed one */
              if (data.id == NODE_ID_META_STATS_CFG) {
                data.timestamp_mono = timestamp;
                monotime = timestamp;
                data.timestamp_boot = data.timestamp_mono;
              } else {
                data.timestamp_boot = timestamp;
                boottime = timestamp;
                data.timestamp_mono = data.timestamp_boot;
              }

              doneNodeMask = doneNodeMask | 1 << data.id;
            }
          }
        }

        LOGW_IF(!debugMsg.str().empty(),
          "deque failed <id,status> list: %s", debugMsg.str().c_str());

        if (doneNodeMask > 0 && doneNodeMask == reqMask) {
          LOGV("reqMask:%d doneNodeMask:%d", reqMask, doneNodeMask);

          /* cross reference */
          uint32_t timeAssignCnt = 0;
          for (auto& data : job.node_data) {
            /* meta cfg input: mono time, other output: boot time */
            if (boottime)
              data.timestamp_boot = boottime;

            if (monotime)
              data.timestamp_mono = monotime;
            LOGV("data.id:%d monotime:%llu boottime:%llu", data.id,
                data.timestamp_mono, data.timestamp_boot);
          }

          if (boottime)
            lastFrameBoottime_ = boottime;
          if (monotime)
            lastFrameMonotime_ = monotime;

          if (job.requestFd_ != -1) {
            LOGD("sensorID(%d) " JOB_PRI " requestFd(%d) nodeIDs(%s)",
                 rawPipeId_, JOB_NUM(job.getJobId()), job.getRequestFd(),
                 nodeIdList.str().c_str());
            tryRecycle(job.getRequestFd());
          }

          requestJobQue_.del(job.getJobId());
          jobDone = true;
        }
      }
    } else {
      std::unique_lock<std::mutex> _l(dequeueLock_);
      dequeueCv_.wait(_l);

      if (!pipeStream_) {
        LOGE("sensor:%d no pipestream or switch to another sensor", rawPipeId_);
        return NSCam::toLiteral(EPipeMgr::NO_OPERATION);
      }
    }
  }

  return resultStatus;
}

void RawPipe::enqueDataDump(std::string& dumpFile,
                               int64_t jobId,
                               uint32_t& sequence) {
  std::lock_guard<std::mutex> _l(pipeStreamLock_);

  if (!pipeStream_)
    return;

  DataDumpJob dumpJob;
  int32_t pipeId = pipeStream_->getEngineId();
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
  LOGD("finish enqueue dump job:%ld frame:%d", jobId, sequence);
  std::unique_lock<std::mutex> _ddl(dataDumpLock_);
  dataDumpCv_.notify_one();
}

/**
 * Event polling thread
 *
 * Wait for next event until cancel.
 *
 * @return status code
 */
void RawPipe::eventLoop() {
  // set thread name
  std::stringstream threadName;
  threadName << "PipeMgr.RP." << rawPipeId_;
  pthread_setname_np(pthread_self(), threadName.str().c_str());
  mtkcam_perfctrl_set_affinity();

#define ONE_SECOND_IN_NANO (1000000000)
  int32_t status = (int32_t)EPipeMgr::NO_ERROR;
  int pollStatus;
  char timeString[TIMESTRING_L];
  struct pollfd pfd = {0, 0, 0};
  std::string entityName;
  std::shared_ptr<V4L2VideoNode> videoNode;
  struct media_entity_desc entityDesc;
  struct v4l2_event event;

  std::shared_ptr<IPipelineDeployment> pipeline =
      pipemgr_->getM2mPipeline(rawPipeId_);

  auto videoDevEntity = pipeStream_->getEngine();
  videoDevEntity->getDevice((std::shared_ptr<V4L2Device>&)videoNode);
  videoDevEntity->getEntityDesc(entityDesc);
  if (nullptr == videoNode) {
      LOGE("[%s] error: videoNode is NULL", __FUNCTION__);
      return;
  }

  std::string devName = videoNode->Name();
  entityName = entityDesc.name;
  entityName = entityName + " :videoNode->Deqevent";
  LOGD("==%s==", entityName.c_str());

  eventLooping_ = true;

  std::vector<SharedV4L2Device> devices;
  devices.push_back(videoNode);
  V4L2DevicePoller poller(std::move(devices));
  while (eventLooping_ && (state_ == RawPipe::State::STREAM_ON ||
                           state_ == RawPipe::State::STREAM_ON_WITH_FRAME)) {
    auto pollStatus = poller.Poll(500);
    const auto& pfd(pollStatus.second[0]);
    switch (pollStatus.first) {
      case 0: {
        LOGD("%s VideoNodeDeqevent timeout", entityName.c_str());
        break;
      }
      case -1: {
        LOGD("VideoNodeDeqevent errno(0x%x)", errno);
        break;
      }
      default: {
        if (pfd.revents & POLLPRI) {
          status = videoNode->DequeueEvent(&event);
          if (status != (int32_t)EPipeMgr::NO_ERROR) {
            LOGE("VideoNodeDeqevent %s Error, (err = %d)", devName.c_str(),
                 status);
          }

          switch (event.type) {
            case V4L2_EVENT_EOS: {
              CAM_TRACE_NAME("eos");
              LOGD("V4L2_EVENT_EOS");

              std::lock_guard<std::mutex> _l(pipeStreamLock_);
              if (pipeStream_)
                pipemgr_->unsubscribeAllEvents(*pipeStream_);
              eventLooping_ = false;

              break;
            }
            case V4L2_EVENT_REQUEST_DUMPED: {
              if (pipemgr_->mIsBufferDumpEnable) {
                CAM_TRACE_NAME("req_dumped");

                PipeJob job;
                bool gotJob = dumpJobQue_.get(0, job, true);

                if (gotJob) {
                  LOGD("V4L2_EVENT_REQUEST_DUMPED, jobId(%" PRId64
                       ") frame_seq(%d)",
                       job.getJobId(), event.u.frame_sync.frame_sequence);
                  enqueDataDump(job.regDumpName_, job.getJobId(),
                                event.u.frame_sync.frame_sequence);
                  dumpJobQue_.del(job.getJobId());
                }
              }
              break;
            }
            default:
              break;
          }
        } else {
          LOGW("%s :no POLLPRI found\n", entityName.c_str());
        }
        break;
      }
    }
  }

  // cancel waiting
  if (!eventLooping_)
    LOGW("cancel event waiting");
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

int32_t RawPipe::dumpStream(std::string& from, std::string& to) {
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

void RawPipe::startDataDump() {
  std::string dumpCtrlHandle = "/sys/kernel/debug/mtk_cam_dbg/" +
                               std::to_string(pipeStream_->getEngineId()) +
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
  if (!pipeStream_)
    return;

  std::string dumpCtrlHandle = "/sys/kernel/debug/mtk_cam_dbg/" +
                               std::to_string(pipeStream_->getEngineId()) +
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
  std::string dumpCtrlHandle = "/sys/kernel/debug/mtk_cam_dbg/" +
                               std::to_string(pipeStream_->getEngineId()) +
                               "/ctrl";
  std::string dumpDataHandle = "/sys/kernel/debug/mtk_cam_dbg/" +
                               std::to_string(pipeStream_->getEngineId()) +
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
        LOGW("invalid data dump frameidx:%ld errno:%s", dumpJob.frameIdx_,
             strerror(errno));
        ::write(fd.get(), readEndCmd.data(), readEndCmd.length());
        dataDumpJobQue_.pop_front();
        errno = 0;
        continue;
      }
      // write to dump file path
      dumpStream(dumpDataHandle, dumpJob.dumpFileName_);
      LOGD("finish dump frame:%lld", dumpJob.frameIdx_);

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
  std::lock_guard<std::mutex> _l(pipeStreamLock_);
  pipeStream_ = boundPipeStream;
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
    LOGD("PipeJobQue ReqJobId(%" PRId64 ")", reqJob.getJobId());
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

}  // namespace isp7
}  // namespace pipemgr
}  // namespace camsys
}  // namespace NSCam
