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

#define LOG_TAG "MtkCam/PipeMgr"

#include <dlfcn.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <unistd.h>

#include <mtk_cam-meta.h>
#include <video/mtk_camera-v4l2-controls.h>
#include <video/mtk_camera-videodev2.h>

#include <internal/mtkcam-core/hw/camsys/pipe_mgr/isp7/CamsysDeployment.h>
#include <internal/mtkcam-core/hw/camsys/pipe_mgr/isp7/PipeMgr.h>
#include <internal/mtkcam-core/hw/camsys/pipe_mgr/isp7/PipeStream.h>
#include <internal/mtkcam-core/hw/camsys/pipe_mgr/isp7/PipelineDeployment.h>
#include <internal/mtkcam-core/hw/camsys/pipe_mgr/isp7/RequestLicenseMgr.h>
#include <internal/mtkcam-core/hw/camsys/pipe_mgr/isp7/StringProvider.h>
#include <internal/mtkcam-core/hw/camsys/pipe_mgr/utils/Log.h>
#include <internal/mtkcam-core/hw/camsys/pipe_mgr/isp7/SensorExternalIspPipe.h>
#include <mtkcam-core/hw/external/IExternalIsp.h>
#include <mtkcam-core/aaahal/ae_mgr/ae_setting.h>
#include <mtkcam-core/utils/Compiler.h>
#include <mtkcam-interfaces/utils/debug/Properties.h>
#include <mtkcam-interfaces/utils/std/Trace.h>
#include <mtkcam-interfaces/utils/std/TypeTraits.h>
#include <mtkcam-interfaces/utils/sys/FileDescriptor.h>

#include <algorithm>
#include <iomanip>
#include <limits>
#include <map>
#include <memory>
#include <regex>
#include <string>
#include <string_view>
#include <thread>
#include <tuple>
#include <type_traits>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

// TODO(MTK): move to mtkcamera kernel uAPI
#define v4l2_frame_interval_which(x) x.reserved[0]
#define v4l2_subdev_format_request_fd(x) x.reserved[0]

#define V4L2_FOURCC_SPECIFIERS "%c%c%c%c"
#define V4L2_FOURCC_ARGS(fourcc)   \
  (fourcc) & 0x7f, ((fourcc) >> 8) & 0x7f, ((fourcc) >> 16) & 0x7f, \
  ((fourcc) >> 24) & 0x7f

CAM_ULOG_DECLARE_MODULE_ID(MOD_PIPEMGR_BASIC)

namespace NSCam {
namespace camsys {
namespace pipemgr {
namespace isp7 {

using ::NSCam::utils::sys::FileDescriptor;

static inline std::string FormatToString(int32_t format) {
  return std::string(reinterpret_cast<char*>(&format), 4);
}

/**
 * IPipeMgr
 *
 */
PipeMgr::PipeMgr()
    : camsysDeploy_(nullptr),
      lastReqLicenseFd_(0),
      lastSofTimeStamp_(0),
      mtkV4l2Cam_(),
      mediaIdx_(0),
      boundPipeStreams_(),
      sparePipeStreams_(),
      max_pdi_size_(0),
      max_pdo_size_(0) {}

PipeMgr::~PipeMgr() {
  LOGD("%s", __FUNCTION__);
  sensorModeStorage_.clear();
  coreInputSizePool_.clear();
  releaseResources();
}

void PipeMgr::setPipeMgr(std::shared_ptr<PipeMgr> pipemgr) {
  pipemgr_ = pipemgr;
  requestLicenseMgr_ = std::make_shared<RequestLicenseMgr>(pipemgr_);
}

std::shared_ptr<IPipeMgr> IPipeMgr::getInstance() {
  LOGV("%s", __FUNCTION__);
  static std::shared_ptr<PipeMgr> pipeMgr =
      std::shared_ptr<PipeMgr>(new PipeMgr);
  pipeMgr->init();
  return pipeMgr;
}

// TODO(MTK): move to utility or somewhere
char* PipeMgr::CurrentTimeUsec(char* timeString) {
  struct timeval tv;

  gettimeofday(&tv, NULL);
  if (snprintf(timeString, TIMEVAL_USEC_L * sizeof(char),
      "%.6ld", tv.tv_usec) < 0)
    LOGE("snprintf return negative value");
  return timeString;
}

// TODO(MTK): move to utility or somewhere
char* PipeMgr::CurrentTime(char* timeString) {
  time_t currentTime;
  char cTimeString[CTIMER_STRING_L];
  struct timeval tv;

  currentTime = time(NULL);
  if (currentTime < 0)
    LOGE("time return negative value");
  gettimeofday(&tv, NULL);

  ctime_r(&currentTime, cTimeString);
  if (snprintf(timeString, (CTIMER_STRING_L + TIMEVAL_USEC_L) * sizeof(char),
           "%.19s.%d", cTimeString, tv.tv_usec) < 0)
    LOGE("snprintf return negative value");
  return timeString;
}

/**
 * Request request allocation
 *
 * Using V4L2 request API to support per-frame-based configuration, it needs to
 * allocate a request_fd first.
 *
 * @return newly allocated request fd
 */
int32_t PipeMgr::allocateRequest() {
  int32_t requestFd = -1;

  if (LIKELY(mtkV4l2Cam_->allocateRequest(mediaIdx_, requestFd) ==
      NSCam::toLiteral(EPipeMgr::NO_ERROR))) {
    lastReqLicenseFd_ = requestFd;
    return requestFd;
  } else {
    LOGE("allocate request failed");
  }

  return 0;
}

/**
 * IRequestLicenseOperator
 */
/**
 * RequestLicense acquiring
 *
 * Using RequestLicense to support per-frame-based configuration
 *
 * @return newly acquired RequestLicense
 */
std::unique_ptr<IRequestLicense> PipeMgr::acquire() {
  CAM_TRACE_NAME("PipeMgr.acquire");
  return requestLicenseMgr_->acquire();
}

/**
 * Duplicate an existed Request License
 *
 * Duplicate an existed Request License does user reference
 * count increasing.
 *
 * @param[in] previous acquired request fd
 * @return RequestLicense with assigned request fd
 */
std::unique_ptr<IRequestLicense> PipeMgr::duplicate(int32_t availableFd) {
  CAM_TRACE_NAME("PipeMgr.duplicate");
  return requestLicenseMgr_->duplicate(availableFd);
}

/**
 * Release a Request License for frame-based request enqueue
 *
 * @param[in] RequestLicense to release
 *
 */
void PipeMgr::release(std::unique_ptr<IRequestLicense>&& reqLicense,
                      bool synchronous, bool verbose) {
  CAM_TRACE_NAME("PipeMgr.release");
  requestLicenseMgr_->release(std::move(reqLicense), synchronous, verbose);
}

/**
 * Reuse an existed Request License
 *
 * In V4L2 framework, a request_fd can be re-init (reuse) to reduce new request
 * allocation overhead after the request is processed.
 * Reusing an existed Request License does request re-init and user reference
 * count increasing.
 *
 * @param[in] requestFd: previously acquired request fd
 * @param[in] skipReinitRequest:
 * close request file descriptor if true; otherwise re-init it
 * @return EPipeMgr::NO_ERROR if the requestFd has been recycled
 * successfully and its ownership is transferred to RequestLicenseMgr.
 *
 * EPipeMgr::NO_OPERATION is returned either the requestFd
 * does not reside in the released information set or
 * the requestFd is still in use by driver.
 * The requestFd ownership retains as is.
 *
 * EPipeMgr::NO_ERROR is returned for other unexpected error
 * so as the requestFd cannot be recycled and its ownership retains as is.
 */
EPipeMgr PipeMgr::recycle(int32_t requestFd, bool skipReinitRequest) {
  CAM_TRACE_NAME(!CAM_TRACE_ENABLED()? "" :
    (std::string("PipeMgr.recycle req(") + std::to_string(requestFd)
     + ") skipReinit(" + std::to_string(skipReinitRequest) + ")").c_str());

  return requestLicenseMgr_->recycle(
    mediaIdx_, *mtkV4l2Cam_, requestFd, skipReinitRequest);
}

/**
 * Enqueue request to driver by assigned request fd
 *
 * @return status code
 *
 */
int32_t PipeMgr::queueRequest(int32_t fd) {
  CAM_TRACE_NAME("PipeMgr.queueRequest");

  // std::lock_guard<std::mutex> _l(lock_);
  int32_t status = NSCam::toLiteral(EPipeMgr::NO_ERROR);

  status = mtkV4l2Cam_->queueRequest(mediaIdx_, fd);
  if (status != NSCam::toLiteral(EPipeMgr::NO_ERROR)) {
    LOGE("queue request:%d fail", fd);
    return status;
  }

  // if the request is the first one, mark haveEnqueued_ and notify all
  // sensorPipe and sensorExternalIspPipe
  if (!haveEnqueued_.load()) {
    LOGD("First request enqueued, requestFd(%d)", fd);
    haveEnqueued_.store(true);
    for (auto& [_, sensorPipe] : sensorPipes_) {
      sensorPipe->onFirstFrameQueued();
    }
    if (external::IExternalIsp::isExternalIspSupported()) {
      for (auto& [_, sensorExternalIspPipe] : sensorExternalIspPipes_) {
        sensorExternalIspPipe->onFirstFrameQueued();
      }
    }
  }

  return status;
}

/**
 * Dynamic loading CCD library as an one-time initialization
 *
 * @return status code: ERROR means error,
 * EPipeMgr::NO_ERROR or EPipeMgr::NO_OPERATION means no error
 */
int32_t PipeMgr::launchCcdLocked() {
  if (LIKELY(mIsCCDLaunched)) {
    LOGV("CCD has been launched, do nothing");
    return NSCam::toLiteral(EPipeMgr::NO_OPERATION);
  }

  static const std::unique_ptr<void, int(*)(void*)> handle(
      dlopen("libccd.so", RTLD_NOW), dlclose);

  if (!handle) {
    LOGE("dlerror: %s", dlerror());
    return NSCam::toLiteral(EPipeMgr::ERROR);
  }

  auto fn_init = (void (*)())dlsym(handle.get(), "ccd_init");
  if (!fn_init) {
    LOGE("dlerror: %s", dlerror());
    return NSCam::toLiteral(EPipeMgr::ERROR);
  }

  (*fn_init)();

  mIsCCDLaunched = true;

  return NSCam::toLiteral(EPipeMgr::NO_ERROR);
}

/**
 * Initialize PipeMgr parameters
 *
 */
void PipeMgr::init() {
  CAM_TRACE_CALL();
  std::lock_guard<std::mutex> _l(lock_);

  // do nothing if MtkCameraV4L2 API has been created
  if (mtkV4l2Cam_)
    return;

  // launch CCD, valid status is either
  // NO_ERROR or NO_OPERATION (i.e. CCD has been launched before)
  auto ccdStatus = launchCcdLocked();
  CAM_ULOGM_ASSERT(ccdStatus == NSCam::toLiteral(EPipeMgr::NO_ERROR) ||
                       ccdStatus == NSCam::toLiteral(EPipeMgr::NO_OPERATION),
                   "launch CCD failed(%d), please check it", ccdStatus);

  mIsBufferDumpEnable = isBufferDumpEnable(true);
  mIsAfDumpEnable = isAfDumpEnable();
  mIsDumpFolderExist = isDumpFolderExist();
  mUseExternalIsp = (NSCam::Utils::Properties::property_get_int32(
      "vendor.debug.camera.externalisp", 0) == 1);

  DynamicLog::determineLevel();
  mLogdEn = NSCam::Utils::ULog::ULogger::isNormalDetailsEnabled(
      NSCam::Utils::ULog::getULogModuleId(__ULOG_MODULE_ID),
      NSCam::Utils::ULog::DETAILS_DEBUG);

  DLOGD("sparePipeStreams size(%zu)", sparePipeStreams_.size());

  // create MtkCameraV4L2 API
  mtkV4l2Cam_.reset(new MtkCameraV4L2API());

  // open media device by the complete topopogy's model name
  const int camsysPipelineEnabledNodes =
      (META_IN_EN | META_OUT_0_EN | META_OUT_1_EN |
       META_OUT_2_EN |                                         // META IN/OUT
       YUVO1_EN | YUVO2_EN | YUVO3_EN | YUVO4_EN | YUVO5_EN |  // YUV OUT
       DRZS4NO1_EN | DRZS4NO2_EN | DRZS4NO3_EN |               // DRZ OUT
       RZH1N2TO1_EN | RZH1N2TO2_EN | RZH1N2TO3_EN |            // RZ  OUT
       RAWI2_EN |                                              // RAW IN
       SVIMGO1_EN | SVIMGO2_EN | EXTMETA_0_EN | EXTMETA_1_EN | EXTMETA_2_EN);

  int32_t status = mtkV4l2Cam_->openMediaDevice(mediaIdx_, kDefs_.mdev_name,
                                                camsysPipelineEnabledNodes);
  if (status != NSCam::toLiteral(EPipeMgr::NO_ERROR)) {
    LOGE("open media device failed(%d)", status);
    return;
  }

  // enumerate media entities
  // TODO(MTK): dynamically setup respective sensor amount of topology
  // TODO(MTK): open all device except sensor to prevent sensor power-on/off
  std::vector<SharedMediaEntity> mediaEntities;  // opened media entities
  const BasicName basicName;
  deviceTopology_ = DeviceTopology();
  status = mtkV4l2Cam_->getMediaEntities(mediaIdx_, mediaEntities,
                                         deviceTopology_, basicName,
                                         &kCompleteTopology_);
  if (status != NSCam::toLiteral(EPipeMgr::NO_ERROR) ||
      mediaEntities.size() == 0) {
    LOGE("collect all media entities failed(%d)", status);
  }

  numSupportSensor = deviceTopology_.sensorIds.size();

  // find all sensors and sensor interfaces thereof (Sensor Set)
  // NOTE: the media link from sensor to sensor interface is IMMUTABLE
  std::unordered_map<isp7::SensorId, SensorPipe::SensorToSensorInterfacePair>
      sensorSet;

  int idxBegin;

  // 1. add media entity to sensor set if its name starts with "sensor"
  // The first deviceTopology_.sensorIds.size() mediaEntities are sensors
  idxBegin = 0;
  for (int i = 0; i < deviceTopology_.sensorIds.size(); ++i) {
    auto&& mediaEntity = mediaEntities[idxBegin + i];

    const std::string entityName{mediaEntity->getName()};
    auto sensorId = isp7::SensorId(std::stoi(entityName.substr(6)));

    // show sensor's source pad information
    std::vector<media_link_desc> links;
    mediaEntity->getLinkDesc(links);
    CAM_ULOGM_ASSERT(links.size() == 1,
                      "sensor-seninf should be 1-to-1 mapping");

    sensorSet[sensorId].first = std::move(mediaEntity);
    DLOGD("add MediaEntity(%s) to the sensor set", entityName.c_str());
  }
  idxBegin += deviceTopology_.sensorIds.size();

  // 2. add media entity to sensor set if it is linked with sensor
  // NOTE:
  //   1. Although only one sensor-seninf enabled media link is allowed,
  //      it is valid for a N-to-1 sensor-seninf relationship.
  //   2. The first deviceTopology_.numSeninf mediaEntities are sensors

  // lambda function used in phase 2
  auto isSensorConnected = [](const SharedMediaEntity& sensor,
                              const SharedMediaEntity& sink) {
    std::vector<media_link_desc> links;

    // get the pad' entity ID at the target of this link
    sensor->getLinkDesc(links);

    CAM_ULOGM_ASSERT(links.size() == 1, "not 1-to-N mapping");

    // return true if sensor media entity's sink pad links to sink entity
    return links[0].sink.entity == sink->getEntityid();
  };

  for (int i = 0; i < deviceTopology_.numSeninf; i++) {
    auto&& mediaEntity = mediaEntities[idxBegin + i];

    // e.g.
    // a. dynamic link (happens between sensor-seninf and raw), e.g.:
    // [sensor0 <===> seninf0] <---> raw0
    // [sensor0 <===> seninf0] <---> raw1
    //
    // b. immutable link (happens between sensor and seninf), e.g.:
    // [sensor0 <===> seninf0] <---> raw0
    // [sensor1 <===> seninf0] <---> raw0
    for (auto& [sensorId, sensorToSeninf] : sensorSet) {
      // add this media entity to sensor-to-seninf set if there is
      // a media link between them.
      // TODO(MTK): check if need to keep senif media entity that is not
      // connected with a sensor media entity
      if (isSensorConnected(sensorToSeninf.first, mediaEntity)) {
        DLOGD("bind MediaEntity(%s) to sensor(%s)", mediaEntity->getName(),
              sensorToSeninf.first->getName());
        sensorToSeninf.second = std::move(mediaEntity);
        break;
      }
    }
  }
  idxBegin += deviceTopology_.numSeninf;

  // 2.1. check all sensor is linked to a seninf
  // NOTE: If it is not, it may be the case that several sensors share the same
  // seninf. Therefore, we check again with other seninfs picked out by other
  // sensors.
  for (auto& [sensorId, sensorToSeninf] : sensorSet) {
    auto& [sensorEntity, seninfEntity] = sensorToSeninf;

    // check if all sensor is linked to a seninf
    if (seninfEntity) {
      DLOGD("sensorEnity(%s) is already linked to seninf(%s)",
            sensorEntity->getName(), seninfEntity->getName());
      continue;
    }
    DLOGD("sensorEntity(%s) is alone, checked with other seninf",
          sensorEntity->getName());

    // alone sensor check with other picked-out seninf
    for (auto& [id, sensorPair] : sensorSet) {
      if (sensorId == id)  // only check with other sensors
        continue;

      auto& [otherSensor, otherSeninf] = sensorPair;
      if (isSensorConnected(sensorEntity, otherSeninf)) {
        LOGD("sensor(%s)and(%s) share seninf(%s)", otherSensor->getName(),
             sensorEntity->getName(), otherSeninf->getName());
        sensorToSeninf.second = otherSeninf;
      }
    }

    if (UNLIKELY(!seninfEntity)) {
      LOGW("NOT FOUND for sensor (%s), dump all MediaEntities.",
           sensorEntity->getName());

      // dump all entities in 'mediaEntities'
      std::string debugMsg("Remaining Entities in mediaEntities: ");
      int32_t idx = 0;
      for (auto& entity : mediaEntities) {
        if (!entity)
          continue;

        debugMsg = debugMsg + entity->getName() + " | ";
        ++idx;

        // print one-line per 30 entities, in case that it is too long to shown.
        if (idx % 30 == 0) {
          LOGW("%s", debugMsg.c_str());
          debugMsg.clear();
        }
      }
      LOGW("%s", debugMsg.c_str());

      // dump enities in 'sensorSet'
      debugMsg = "Entities in sensorSet: ";
      for (auto& [id, sensorPair] : sensorSet) {
        auto& [sen, inf] = sensorPair;
        debugMsg = debugMsg + std::to_string(id) + "/" + sen->getName() +
                   " -> " + inf->getName() + " | ";
      }
      LOGW("%s", debugMsg.c_str());
    }
  }

  std::unique_ptr<std::string, std::function<void(std::string*)>> debugMsg(
    new std::string, [](auto&& ptr) {
      LOGD_P("init", "%s", ptr->c_str());
      delete ptr; });

  // 3. find all raw/camsv/mraw (engine) media entities (Camsys Pipeline Set) &
  //    stream media entities (Camsys Pipeline Set)
  auto addPipeStream = [&](const std::string engineType,
                       const int engineId,
                       auto&& mediaEntity) -> void {
    std::lock_guard<std::mutex> _l(pipeStreamsLock_);

    if (!mediaEntity) return;
    // TODO(rawpipe): create rawpipe after pipemgr share_frome_this
    const std::string entityName{mediaEntity->getName()};

    // create PipeStream and add engine to it
    auto pipeStream = std::make_shared<PipeStream>(
        engineType, engineId, shared_from_this(), debugMsg.get());
    pipeStream->addMediaEntity(pipeStream->toEngineEntityId(engineType),
                               std::move(mediaEntity));
    sparePipeStreams_.push_back(std::move(pipeStream));
  };

  auto addVideoNode = [&](const std::string engineName,
                          const int engineId,
                          const std::string streamName,
                          auto&& mediaEntity) -> void {
    std::lock_guard<std::mutex> _l(pipeStreamsLock_);

    if (!mediaEntity) return;
    // add media entity to the PipeStream instance belonging to the same
    // engine
    auto result =
        std::find_if(sparePipeStreams_.begin(), sparePipeStreams_.end(),
                     [&engineName](const auto& pipeStream) {
                        return pipeStream->belongs(engineName);
                     });
    if (result != sparePipeStreams_.end()) {
      DLOGD("[%s] stream media entity(%s) belongs to PipeStream(%s)",
            std::to_string(engineId).c_str(), streamName.c_str(),
            (*result)->getEngine()->getName());
      (*result)->addMediaEntity(
          (*result)->toStreamEntityId(engineName, streamName),
          std::move(mediaEntity));
    } else {
      LOGE(
          "[%s] cannot find suitable PipeStream for stream media "
          "entity(%s)",
          std::to_string(engineId).c_str(), streamName.c_str());
    }
  };

  debugMsg->append("created");
  debugMsg.reset();

  // raw engine and it's video node
  int numVideoNode;
  int numEngine;
  numEngine = deviceTopology_.rawEngines.size();
  for (int rawId = 0; rawId < numEngine; rawId++) {
    // engine
    addPipeStream(kDefs_.raw_prefix, rawId, mediaEntities[idxBegin]);
    idxBegin++;

    std::string engineName = basicName.mdev_name + " " + basicName.raw_prefix +
                             "-" + std::to_string(rawId);
    // meta-input
    numVideoNode =
      deviceTopology_.rawEngines[rawId][basicName.tuning_source_suffix];
    for (int i = 0; i < numVideoNode; i++) {
      addVideoNode(engineName, rawId, basicName.tuning_source_suffix,
                   mediaEntities[idxBegin + i]);
    }
    idxBegin +=
      deviceTopology_.rawEngines[rawId][basicName.tuning_source_suffix];

    // rawi
    numVideoNode = deviceTopology_.rawEngines[rawId][basicName.rawi_suffix];
    for (int i = 0; i < numVideoNode; i++) {
      const std::string nodeName = basicName.rawi_suffix + "-" +
                                   std::to_string(2+i);
      addVideoNode(engineName, rawId, nodeName, mediaEntities[idxBegin + i]);
    }
    idxBegin += deviceTopology_.rawEngines[rawId][basicName.rawi_suffix];

    // main-stream
    numVideoNode = deviceTopology_.rawEngines[rawId][basicName.raw_sink_suffix];
    for (int i = 0; i < numVideoNode; i++) {
      addVideoNode(engineName, rawId, basicName.raw_sink_suffix,
                   mediaEntities[idxBegin + i]);
    }
    idxBegin += deviceTopology_.rawEngines[rawId][basicName.raw_sink_suffix];

    // yuvo
    numVideoNode =
      deviceTopology_.rawEngines[rawId][basicName.yuvo_sink_inffix];
    for (int i = 0; i < numVideoNode; i++) {
      const std::string nodeName = basicName.yuvo_sink_inffix + "-" +
                                   std::to_string(1+i);
      addVideoNode(engineName, rawId, nodeName, mediaEntities[idxBegin + i]);
    }
    idxBegin += deviceTopology_.rawEngines[rawId][basicName.yuvo_sink_inffix];

    // drzs4no
    numVideoNode =
      deviceTopology_.rawEngines[rawId][basicName.drzs4no_sink_infix];
    for (int i = 0; i < numVideoNode; i++) {
      const std::string nodeName = basicName.drzs4no_sink_infix + "-" +
                                   std::to_string(1+i);
      addVideoNode(engineName, rawId, nodeName, mediaEntities[idxBegin + i]);
    }
    idxBegin += deviceTopology_.rawEngines[rawId][basicName.drzs4no_sink_infix];

    // rzh1n2to
    numVideoNode =
      deviceTopology_.rawEngines[rawId][basicName.rzh1n2to_sink_infix];
    for (int i = 0; i < numVideoNode; i++) {
      const std::string nodeName = basicName.rzh1n2to_sink_infix + "-" +
                                   std::to_string(1+i);
      addVideoNode(engineName, rawId, nodeName, mediaEntities[idxBegin + i]);
    }
    idxBegin +=
      deviceTopology_.rawEngines[rawId][basicName.rzh1n2to_sink_infix];

    // sv-imgo
    numVideoNode =
      deviceTopology_.rawEngines[rawId][basicName.sv_imgo_sink_infix];
    for (int i = 0; i < numVideoNode; i++) {
      const std::string nodeName = basicName.sv_imgo_sink_infix + "-" +
                                   std::to_string(1+i);
      addVideoNode(engineName, rawId, nodeName, mediaEntities[idxBegin + i]);
    }
    idxBegin += deviceTopology_.rawEngines[rawId][basicName.sv_imgo_sink_infix];

    // partial-meta
    numVideoNode =
      deviceTopology_.rawEngines[rawId][basicName.tuning_sink_infix];
    for (int i = 0; i < numVideoNode; i++) {
      const std::string nodeName = basicName.tuning_sink_infix + "-" +
                                   std::to_string(0+i);
      addVideoNode(engineName, rawId, nodeName, mediaEntities[idxBegin + i]);
    }
    idxBegin += deviceTopology_.rawEngines[rawId][basicName.tuning_sink_infix];

    // ext-meta
    numVideoNode = deviceTopology_.rawEngines[rawId][basicName.ext_sink_infix];
    for (int i = 0; i < numVideoNode; i++) {
      const std::string nodeName = basicName.ext_sink_infix + "-" +
                                   std::to_string(0+i);
      addVideoNode(engineName, rawId, nodeName, mediaEntities[idxBegin + i]);
    }
    idxBegin += deviceTopology_.rawEngines[rawId][basicName.ext_sink_infix];
  }

  // camsv engine and it's video node
  numEngine = deviceTopology_.camsvEngines.size();
  for (int camsvId = 0; camsvId < numEngine; camsvId++) {
    // engine
    addPipeStream(kDefs_.camsv_prefix, camsvId, mediaEntities[idxBegin]);
    idxBegin++;

    std::string engineName = basicName.mdev_name + " " +
                             basicName.camsv_prefix +
                             "-" + std::to_string(camsvId);
    // main-stream
    numVideoNode =
      deviceTopology_.camsvEngines[camsvId][basicName.camsv_sink_suffix];
    for (int i = 0; i < numVideoNode; i++) {
      addVideoNode(engineName, camsvId, basicName.camsv_sink_suffix,
                   mediaEntities[idxBegin + i]);
    }
    idxBegin +=
      deviceTopology_.camsvEngines[camsvId][basicName.camsv_sink_suffix];
  }

  // mraw engine and it's video node
  numEngine = deviceTopology_.mrawEngines.size();
  for (int mrawId = 0; mrawId < numEngine; mrawId++) {
    // engine
    addPipeStream(kDefs_.mraw_prefix, mrawId, mediaEntities[idxBegin]);
    idxBegin++;

    std::string engineName = basicName.mdev_name + " " + basicName.mraw_prefix +
                             "-" + std::to_string(mrawId);
    // meta-input
    numVideoNode =
      deviceTopology_.mrawEngines[mrawId][basicName.mraw_tuning_source_suffix];
    for (int i = 0; i < numVideoNode; i++) {
      addVideoNode(engineName, mrawId, basicName.mraw_tuning_source_suffix,
                   mediaEntities[idxBegin + i]);
    }
    idxBegin +=
      deviceTopology_.mrawEngines[mrawId][basicName.mraw_tuning_source_suffix];

    // partial-meta
    numVideoNode =
      deviceTopology_.mrawEngines[mrawId][basicName.mraw_tuning_sink_infix];
    for (int i = 0; i < numVideoNode; i++) {
      const std::string nodeName = basicName.mraw_tuning_sink_infix + "-" +
                                   std::to_string(0+i);
      addVideoNode(engineName, mrawId, nodeName, mediaEntities[idxBegin + i]);
    }
    idxBegin +=
      deviceTopology_.mrawEngines[mrawId][basicName.mraw_tuning_sink_infix];
  }

  status = mtkV4l2Cam_->resetAllLinks(mediaIdx_);
  if (status != (int32_t)EPipeMgr::NO_ERROR)
    LOGE("resetAllLinks Error");

  setPipeMgr(shared_from_this());

  // create SensorPipe for later use
  for (auto & [sensorId, sensorToSeninf] : sensorSet)
    createSensorPipeLocked(sensorId, &sensorToSeninf);

  // create SensorExternalIspPipe for later use
  if (external::IExternalIsp::isExternalIspSupported()) {
    for (auto & [ sensorId, sensorToSeninf ] : sensorSet) {
      createSensorExternalIspPipeLocked(sensorId, &sensorToSeninf);
    }
  }

  // create RawPipe
  for (auto id = 0; id < deviceTopology_.rawEngines.size(); id++)
    createRawPipeLocked(id);

  // PDE: Query the PD_block_info from ALL PD sensor and calculate corresponded
  // PD max size. Then, find the MAX max_size of all sensor and record them in
  // pipemgr. If it is not PDE sensor, the 0 size is returned.
  {
    for (const auto& [sensorId, sensorToSeninf] : sensorSet) {
      uint32_t pdi_size = 0, pdo_size = 0;

      // need SensorPipes
      auto sensorPipe(getSensorPipe(sensorId, SENSOR_RAW_PIPELINE));
      if (sensorPipe->queryPDESize(pdi_size, pdo_size) ==
          NSCam::toLiteral(EPipeMgr::NO_ERROR)) {
        max_pdi_size_ = std::max(max_pdi_size_, pdi_size);
        max_pdo_size_ = std::max(max_pdo_size_, pdo_size);
      }
    }

    LOGD("max pdo size(%u) pdi size(%u)", max_pdo_size_, max_pdi_size_);
  }
}

/**
 * Reset PipeMgr to initial state
 *
 */
void PipeMgr::reset() {
  LOGD("%s", __FUNCTION__);
  cleanInstance();
  init();
}

/**
 * release allocated resource
 *
 */
void PipeMgr::releaseResources() {
  CAM_TRACE_CALL();

  std::lock_guard<std::mutex> _l(lock_);
  int32_t status = NSCam::toLiteral(EPipeMgr::NO_ERROR);

  LOGD("%s", __FUNCTION__);

  if (mtkV4l2Cam_) {
    status = mtkV4l2Cam_->resetAllLinks(mediaIdx_);
    if (status != NSCam::toLiteral(EPipeMgr::NO_ERROR))
      LOGE("resetAllLinks Error");

    status = mtkV4l2Cam_->closeMediaDevice(mediaIdx_);
    if (status != NSCam::toLiteral(EPipeMgr::NO_ERROR))
      LOGE("closeMediaDevice Error");
    camsysDeploy_.reset();
    sensorPipes_.clear();
    rawPipes_.clear();
    sensorExternalIspPipes_.clear();

    {
      std::lock_guard<std::mutex> _l(pipeStreamsLock_);
      sparePipeStreams_.clear();
      boundPipeStreams_.clear();
    }

    lastReqLicenseFd_ = 0;
    lastSofTimeStamp_ = 0;
    haveEnqueued_ = false;

    if (requestLicenseMgr_) {
      requestLicenseMgr_->dump();
      requestLicenseMgr_.reset();
    }

    mtkV4l2Cam_.reset();
  }
}

/**
 * De-initialize PipeMgr
 */
void PipeMgr::cleanInstance() {
  CAM_TRACE_CALL();

  std::lock_guard<std::mutex> _l(lock_);

  LOGD("%s", __FUNCTION__);

  if (mtkV4l2Cam_) {
    camsysDeploy_.reset();
    // initialize RequestLicenseMgr
    {
      requestLicenseMgr_->dump();
      requestLicenseMgr_.reset();
      setPipeMgr(shared_from_this());
    }

    lastReqLicenseFd_ = 0;
    lastSofTimeStamp_ = 0;
    haveEnqueued_ = false;

    // TODO(mIsCCDLaunched): initialize mIsCCDLaunched only if CCD unint API
    // is offered
    // mIsCCDLaunched = false;

    // reset PipeStream (all PipeStream are pushed into sparePipeStreams_)
    {
      std::lock_guard<std::mutex> _l(pipeStreamsLock_);

      // pipeStream
      for (auto& [sensorIdx, channel2PipeStream] : boundPipeStreams_) {
        for (auto& [channeIdx, pipeStream] : channel2PipeStream) {
          sparePipeStreams_.push_front(pipeStream);
          LOGE("All pipeStreams must be unbinded before calling of "
               "cleanInstance, find pipeStream binding with sensor(%d)",
               sensorIdx);
        }
      }

      // m2m pipeStream
      for (auto& [m2mIdx, pipeStream] : boundM2mPipeStreams_) {
        sparePipeStreams_.push_front(pipeStream);
        LOGE("All m2m pipeStreams must be unbinded before calling of "
             "cleanInstance, find pipeStream binding with m2mIdx(%d)",
             m2mIdx);
      }

      boundPipeStreams_.clear();
      boundM2mPipeStreams_.clear();
    }

    // reset SensorPipe
    // to do: reuse the code in destroySensorPipe()
    {
      for (auto& [sensorIdx, _] : sensorPipes_) {
        auto search = sensorPipes_.find(isp7::SensorId(sensorIdx));
        if (search == sensorPipes_.end()) {
          LOGW("do nothing since there is no SensorPipe with sensorId(%u)",
               sensorIdx);
          return;
        }

        // Because of the complexity of SensorPipe instance,
        // such as its internal threads, we adopt recreation
        // instead of resetting its data member one by one with
        // the risk of the cumbersome thread lifecycle control.
        auto& sensorPipe(search->second);
        DLOGD(
            "[old] sensorId(%d) sensor(0x%" PRIxPTR ") seninf(0x%" PRIxPTR ")",
            NSCam::toLiteral(sensorPipe->sensorId_),
            reinterpret_cast<intptr_t>(sensorPipe->getSensor().get()),
            reinterpret_cast<intptr_t>(sensorPipe->getSensorInterface().get()));

        sensorPipe.reset(new SensorPipe(std::move(*sensorPipe)));
        DLOGD(
            "[new] sensorId(%d) sensor(0x%" PRIxPTR ") seninf(0x%" PRIxPTR ")",
            NSCam::toLiteral(sensorPipe->sensorId_),
            reinterpret_cast<intptr_t>(sensorPipe->getSensor().get()),
            reinterpret_cast<intptr_t>(sensorPipe->getSensorInterface().get()));

        LOGD("remaining SensorPipe amount(%zu)", sensorPipes_.size());
      }
    }

    // reset RawPipe
    // to do: reuse the code in destroyRawPipe()
    {
      for (auto& [rawIdx, _] : rawPipes_) {
        auto search = rawPipes_.find(rawIdx);
        if (search == rawPipes_.end()) {
          LOGW("do nothing since there is no RawPipe with Id(%u)", rawIdx);
          return;
        }

        // Because of the complexity of RawPipe instance,
        // such as its internal threads, we adopt recreation
        // instead of resetting its data member one by one with
        // the risk of the cumbersome thread lifecycle control.
        auto& rawPipe(search->second);
        LOGV("[old] sensorId(%d)", rawPipe->getId());

        rawPipe.reset(new RawPipe(std::move(*rawPipe)));
        LOGV("[new] sensorId(%d)", rawPipe->getId());

        LOGD("remaining RawPipe amount(%zu)", rawPipes_.size());
      }
    }

    int32_t status = mtkV4l2Cam_->resetAllLinks(mediaIdx_);
    if (status != (int32_t)EPipeMgr::NO_ERROR)
      LOGE("resetAllLinks Error");
  }

  return;
}

/**
 * read value of haveEnqueued
 *
 */
bool PipeMgr::haveEnqueued() {
  return haveEnqueued_.load();
}

/**
 * Get currently supported concurrent stream amount
 */
uint32_t PipeMgr::getSupportStreamAmount() {
  return RAW_STREAM_NUM;
}

/**
 * Retrieve current camsys deployment
 *
 * @return current camsys deployment
 */
std::shared_ptr<ICamsysDeployment> PipeMgr::getCurrentDeployment() {
  std::lock_guard<std::mutex> _l(lock_);
  LOGD("%s", __FUNCTION__);

  return camsysDeploy_;
}

/**
 * Retrieve camsys deployment builder
 *
 * @return camsys deployment builder
 */
std::shared_ptr<ICamsysDeploymentBuilder> PipeMgr::getDeploymentBuilder() {
  std::shared_ptr<PipeMgr> pipeMgr = shared_from_this();
  return std::static_pointer_cast<ICamsysDeploymentBuilder>(pipeMgr);
}

/**
 * Retrieve sensorpipe provider
 *
 * @return sensorpipe provider
 */
std::shared_ptr<ISensorPipeProvider> PipeMgr::getSensorPipeProvider() {
  std::shared_ptr<PipeMgr> pipeMgr = shared_from_this();
  return std::static_pointer_cast<ISensorPipeProvider>(pipeMgr);
}

/**
 * Retrieve rawpipe provider
 *
 * @return rawpipe provider
 */
std::shared_ptr<IRawPipeProvider> PipeMgr::getRawPipeProvider() {
  std::shared_ptr<PipeMgr> pipeMgr = shared_from_this();
  return std::static_pointer_cast<IRawPipeProvider>(pipeMgr);
}

/**
 * Retrieve capability consultant
 *
 * @return capability consultant provider
 */
std::shared_ptr<IPipeCapability> PipeMgr::getCapabilityConsultant() {
  std::shared_ptr<PipeMgr> pipeMgr = shared_from_this();
  return std::static_pointer_cast<IPipeCapability>(pipeMgr);
}

/**
 * get RAW PipeStream instances.
 * Each PipeStream instance is a proxy of a camsys RAW subdevice.
 *
 * @return spare PipeStream instances
 */
std::vector<std::shared_ptr<IPipeStream>> PipeMgr::getRAWPipeStreams() {
  std::lock_guard<std::mutex> _l(pipeStreamsLock_);

  // find from the spare PipeStream list
  std::vector<std::shared_ptr<IPipeStream>> result;
  for (auto&& pipeStream : sparePipeStreams_) {
    if (pipeStream->getEngineType() == EngineType::RAW)
      result.push_back(std::static_pointer_cast<IPipeStream>(pipeStream));
  }

  // find from the bound Pipestream list
  for (const auto& [_, pipeStreams] : boundPipeStreams_) {
    for (const auto& [_, pipeStream] : pipeStreams) {
      if (pipeStream->getEngineType() == EngineType::RAW)
        result.push_back(std::static_pointer_cast<IPipeStream>(pipeStream));
    }
  }

  LOGW_IF(result.empty(), "there is no spare PipeStream now...");

  return result;
}

/**
 * Query Current Sensor Frame Length Information
 *
 * @param[in] sensorId: the sensor to query for
 * @return a tuple of {stable frame length, current set frame length} in us
 * @return a tuple of {1 , 1} when failure occurs
 */
std::tuple<uint32_t, uint32_t> PipeMgr::getCurrentSensorFrameLengthInfo(
    uint32_t sensorId, uint32_t pipelineSchema) {
  auto sensorPipe = getSensorPipe(sensorId, pipelineSchema);
  CAM_ULOGM_ASSERT(sensorPipe.get(), "invalid sensor pipe, given sensorId(%zu) "
    "and pipelineSchema(%zu)", sensorId, pipelineSchema);
  const auto [stableFL, curFL] = sensorPipe->queryFrameLengthInfo();
  LOGD("sensorId(%zu) with pipelineSchema(%zu): stableFL(%zu) / currentFL(%zu)",
       sensorId, pipelineSchema, stableFL, curFL);
  return {stableFL, curFL};
}

EPipeMgr PipeMgr::allocateKernelWorkingBuffer(const uint64_t size,
                                              int32_t& fd) {
  // no implementation in ISP7
  return EPipeMgr::NO_ERROR;
}

EPipeMgr PipeMgr::allocateKernelWorkingBufferBySensor(const uint32_t sensorId,
                                                      const uint64_t size) {
  LOGW("This API should not de invoked in ISP7/ISP7S");
  return EPipeMgr::NO_ERROR;
}

EPipeMgr PipeMgr::freeKernelWorkingBuffer(const int32_t fd) {
  // no implementation in ISP7
  return EPipeMgr::NO_ERROR;
}

EPipeMgr PipeMgr::freeKernelWorkingBufferBySensor(const uint32_t sensorId) {
  LOGW("This API should not de invoked in ISP7/ISP7S");
  return EPipeMgr::NO_ERROR;
}

void PipeMgr::dumpKernelWorkingBuffers() {
  // no implementation in ISP7
  return;
}

/**
 * Query Pad Formats
 *
 * @param[in] pad: V4L2 subdev pad number
 * @param[in] Entity: Media Entity of the V4L2 subdev to query for
 * @param[out] formats: All supported pad formats
 * @return status code
 */
int32_t PipeMgr::queryPadFormats(unsigned int pad,
                                 SharedMediaEntity Entity,
                                 std::vector<uint32_t>& formats) {
  CAM_TRACE_CALL();

  std::shared_ptr<V4L2Subdevice> videonode;
  struct media_entity_desc entity;
  Entity->getDevice((std::shared_ptr<V4L2Device>&)videonode);
  Entity->getEntityDesc(entity);

  if (pad >= entity.pads) {
    LOGE("%s : Invalid pad: %u", __FUNCTION__, pad);
    return -1;
  }

  CAM_ULOGM_ASSERT(videonode, "Get videonode fail!");
  for (uint32_t& code : videonode->enumPadCodes(pad)) {
    LOGV("collect code:0x%x", code);
    formats.push_back(code);
  }

  if (formats.size() == 0) {
    LOGE("%s : pad %d, videonode->enumPadCodes failed", __FUNCTION__, pad);
    return -1;
  }
  return NSCam::toLiteral(EPipeMgr::NO_ERROR);
}

/**
 * Control setting to camsys driver
 *
 * @param[in] subDevEntity: subdevice the control expecting to be set
 * @param[in] control: the control setting id and value
 * @param[in] isDefault: true to set control with default value by querying
 * @param[in] immediate: false for control by request, true for non-request
 * control
 */
int32_t PipeMgr::setControl(SharedMediaEntity subDevEntity,
                            SensorControl& control,
                            bool isDefault,
                            bool immediate,
                            bool verbose) {
  CAM_TRACE_NAME(!CAM_TRACE_ENABLED()? "" :
    (std::string("setControl-") + subDevEntity->getName() + "-CID:"
     + StringProvider::toString(CtrlId(control.id)) + "-VAL:"
     + std::to_string(control.value)).c_str());

  std::shared_ptr<V4L2Subdevice> subDevice;
  struct media_entity_desc entityDesc;
  int32_t status;
  int requestFd;

  subDevEntity->getDevice((std::shared_ptr<V4L2Device>&)subDevice);
  subDevEntity->getEntityDesc(entityDesc);
  CAM_ULOGM_ASSERT(subDevice, "Get subDevice fail!");

  if (verbose)
    LOGD("%s(%s:0x%"  PRIx64 ")", entityDesc.name,
         StringProvider::toString(CtrlId(control.id)).c_str(), control.value);
  else
    DLOGD("%s(%s:0x%" PRIx64 ")", entityDesc.name,
          StringProvider::toString(CtrlId(control.id)).c_str(), control.value);

  // change control's value to subdevice's default value if isDefault is
  // set to true
  if (isDefault) {
    // query the attributes of a control
    struct v4l2_queryctrl queryCtrl;
    queryCtrl.id = control.id;
    status = subDevice->QueryControl(&queryCtrl);
    if (status != NSCam::toLiteral(EPipeMgr::NO_ERROR)) {
      LOGE("%s : QueryControl :%d failed errno:%s", __FUNCTION__, queryCtrl.id,
           strerror(errno));
      return status;
    }

    control.value = queryCtrl.default_value;

    DLOGD("cid(%s) use default control value(%d)",
          StringProvider::toString(queryCtrl.id).c_str(),
          queryCtrl.default_value);
    LOGV("QueryControl Value range : %d to %d, Value step :%d",
         queryCtrl.minimum, queryCtrl.maximum, queryCtrl.step);
  }

  requestFd = immediate ? -1 :
              control.request_fd < 0 ? -1 :
              control.request_fd;

  if (control.id == V4L2_CID_EXPOSURE ||
      control.id == V4L2_CID_MTK_CAM_SYNC_ID ||
      control.id == V4L2_CID_MTK_CAM_FEATURE) {
    status =
        subDevice->SetControl(static_cast<int>(control.id),
                              static_cast<int64_t>(control.value), requestFd);
  } else {
    status =
        subDevice->SetControl(static_cast<int>(control.id),
                              static_cast<int32_t>(control.value), requestFd);
  }

  if (status != NSCam::toLiteral(EPipeMgr::NO_ERROR)) {
    LOGE("%s : SetControl :%d with value : %lld failed errno:%s", __FUNCTION__,
         control.id, control.value, strerror(errno));
    return status;
  }
  return NSCam::toLiteral(EPipeMgr::NO_ERROR);
}

/**
 * Control setting to camsys driver
 *
 * @param[in] subDevEntity: subdevice the control expecting to be set
 * @param[in] ext_control: the extension control
 * @param[in] requestFd: >= 0 for control by request, -1 for non-request control
 */
int32_t PipeMgr::setControl(SharedMediaEntity subDevEntity,
                            struct v4l2_ext_control* ext_control,
                            int32_t requestFd) {
  CAM_TRACE_CALL();

  std::shared_ptr<V4L2Subdevice> subDevice;
  struct media_entity_desc entityDesc;

  subDevEntity->getDevice((std::shared_ptr<V4L2Device>&)subDevice);
  subDevEntity->getEntityDesc(entityDesc);

  CAM_ULOGM_ASSERT(subDevice, "Get subDevice fail!");
  int32_t status = subDevice->SetControl(ext_control, requestFd);
  if (status != NSCam::toLiteral(EPipeMgr::NO_ERROR)) {
    LOGE("%s failed(%s)",
      StringProvider::toString(CtrlId(ext_control->id)).c_str(),
      strerror(errno));
    return status;
  }

  DLOGD("%s(%s) requestFd(%d)",
        entityDesc.name,
        StringProvider::toString(CtrlId(ext_control->id)).c_str(),
        requestFd);

  return NSCam::toLiteral(EPipeMgr::NO_ERROR);
}

/**
 * Control try-setting to driver
 *
 * @param[in] subDevEntity: subdevice the control expecting to be set
 * @param[in] controlId: the control setting id
 * @param[in] controlValue: the control setting value
 */
int32_t PipeMgr::tryControl(SharedMediaEntity subDevEntity,
                            uint32_t controlId,
                            uint64_t& controlValue,
                            bool isDefault) {
  CAM_TRACE_CALL();

  std::shared_ptr<V4L2Subdevice> subDevice;
  struct media_entity_desc entityDesc;
  int32_t status;

  subDevEntity->getDevice((std::shared_ptr<V4L2Device>&)subDevice);
  subDevEntity->getEntityDesc(entityDesc);
  CAM_ULOGM_ASSERT(subDevice, "Get subDevice fail!");

  // change control's value to subdevice's default value if isDefault is
  // set to true
  if (isDefault) {
    // query the attributes of a control
    struct v4l2_queryctrl queryCtrl;
    queryCtrl.id = controlId;
    status = subDevice->QueryControl(&queryCtrl);
    if (status != NSCam::toLiteral(EPipeMgr::NO_ERROR)) {
      LOGE("%s : QueryControl :%d failed errno:%s", __FUNCTION__, queryCtrl.id,
           strerror(errno));
      return status;
    }

    controlValue = queryCtrl.default_value;

    DLOGD("cid(%s) use default control value(%d)",
          StringProvider::toString(queryCtrl.id).c_str(),
          queryCtrl.default_value);

    LOGV("QueryControl Value range : %d to %d, Value step :%d",
         queryCtrl.minimum, queryCtrl.maximum, queryCtrl.step);
  }

  status = subDevice->TryControl(static_cast<int>(controlId),
                                 reinterpret_cast<int64_t*>(&controlValue));
  if (status != NSCam::toLiteral(EPipeMgr::NO_ERROR)) {
    LOGE("%s : TryControl :0x%x with value : %d failed error:%s", __FUNCTION__,
         controlId, controlValue, strerror(errno));
    return status;
  }

  LOGD("%s(%s:%" PRId64 ")", entityDesc.name,
       StringProvider::toString(CtrlId(controlId)).c_str(), controlValue);

  return NSCam::toLiteral(EPipeMgr::NO_ERROR);
}

/**
 * Control try-setting to driver
 *
 * @param[in] subDevEntity: subdevice the control expecting to be set
 * @param[in] ext_control: the extension control
 */
int32_t PipeMgr::tryControl(SharedMediaEntity subDevEntity,
                            struct v4l2_ext_control* ext_control,
                            bool isDefault) {
  CAM_TRACE_CALL();

  std::shared_ptr<V4L2Subdevice> subDevice;
  struct media_entity_desc entityDesc;
  struct v4l2_queryctrl queryCtrl;
  int32_t status;

  subDevEntity->getDevice((std::shared_ptr<V4L2Device>&)subDevice);
  subDevEntity->getEntityDesc(entityDesc);
  CAM_ULOGM_ASSERT(subDevice, "Get subDevice fail!");

  queryCtrl.id = ext_control->id;
  status = subDevice->QueryControl(&queryCtrl);
  if (status != NSCam::toLiteral(EPipeMgr::NO_ERROR)) {
    LOGE("%s : QueryControl :%d failed", __FUNCTION__, queryCtrl.id);
    return status;
  }
  LOGV("QueryControl ID : 0x%x, default value: %d", queryCtrl.id,
       queryCtrl.default_value);
  LOGV("QueryControl Value range : %d to %d, Value step :%d", queryCtrl.minimum,
       queryCtrl.maximum, queryCtrl.step);

  status = subDevice->TryControl(ext_control);
  if (status != NSCam::toLiteral(EPipeMgr::NO_ERROR)) {
    LOGE("%s : TryControl :%d failed error:%s", __FUNCTION__, ext_control->id,
         strerror(errno));
    return status;
  }

  LOGD("%s(%s)",
       entityDesc.name,
       StringProvider::toString(CtrlId(ext_control->id)).c_str());

  return NSCam::toLiteral(EPipeMgr::NO_ERROR);
}

/**
 * Control getting from camsys driver
 *
 * @param[in] subDevEntity: subdevice the control expecting to be set
 * @param[in] control_id: the control setting id
 * @param[in] control_value: the control setting value
 */
int32_t PipeMgr::getControl(SharedMediaEntity subDevEntity,
                            uint32_t controlId,
                            uint64_t& controlValue) {
  CAM_TRACE_CALL();

  std::shared_ptr<V4L2Subdevice> subDevice;
  struct media_entity_desc entityDesc;
  int status;

  subDevEntity->getDevice((std::shared_ptr<V4L2Device>&)subDevice);
  subDevEntity->getEntityDesc(entityDesc);

  CAM_ULOGM_ASSERT(subDevice, "Get subDevice fail!");
  status = subDevice->GetControl(controlId,
                                 reinterpret_cast<int64_t*>(&controlValue));
  if (status < 0) {
    LOGE("%s : GetControl :0x%x with value : %lu failed error:%s", __FUNCTION__,
         controlId, controlValue, strerror(errno));
    return status;
  }

  LOGD("%s(%s:%lu)", entityDesc.name,
       StringProvider::toString(CtrlId(controlId)).c_str(), controlValue);

  return NSCam::toLiteral(EPipeMgr::NO_ERROR);
}

/**
 * Control getting from camsys driver
 *
 * @param[in] subDevEntity: subdevice the control expecting to be set
 * @param[in] ext_control: extension control
 */
int32_t PipeMgr::getControl(SharedMediaEntity subDevEntity,
                            struct v4l2_ext_control* ext_control) {
  CAM_TRACE_CALL();

  std::shared_ptr<V4L2Subdevice> subDevice;
  struct media_entity_desc entityDesc;
  int32_t status;

  subDevEntity->getDevice((std::shared_ptr<V4L2Device>&)subDevice);
  subDevEntity->getEntityDesc(entityDesc);

  CAM_ULOGM_ASSERT(subDevice, "Get subdevice fail!");
  status = subDevice->GetControl(ext_control);
  if (status != NSCam::toLiteral(EPipeMgr::NO_ERROR)) {
    LOGE("%s : GetControl :%d failed error:%s", __FUNCTION__, ext_control->id,
         strerror(errno));
    return status;
  }

  LOGD("%s(%s:%d)", entityDesc.name,
       StringProvider::toString(CtrlId(ext_control->id)).c_str(),
       ext_control->value);

  return 0;
}

int32_t PipeMgr::getFrameIntervals(
    SharedMediaEntity Entity,
    struct v4l2_subdev_frame_interval& frameInterval) {
  CAM_TRACE_CALL();

  std::shared_ptr<V4L2Subdevice> subdevice;
  struct media_entity_desc Entity_desc;
  int status;
  string entityName;
  Entity->getDevice((std::shared_ptr<V4L2Device>&)subdevice);
  Entity->getEntityDesc(Entity_desc);

  entityName = Entity_desc.name;
  entityName = entityName + " :subdevice->GetFrameInterval";
  CAM_ULOGM_ASSERT(subdevice, "Get subdevice fail!");
  status = subdevice->GetFrameInterval(frameInterval);
  entityName = entityName + " pad " +
               std::to_string(frameInterval.pad) + " frameinterval " +
               std::to_string(frameInterval.interval.numerator) + "/" +
               std::to_string(frameInterval.interval.denominator);

  if (status != NSCam::toLiteral(EPipeMgr::NO_ERROR)) {
    LOGE("==%s(%d) failed==", __FUNCTION__, status);
    return status;
  }
  LOGD("==%s==", entityName.c_str());

  return NSCam::toLiteral(EPipeMgr::NO_ERROR);
}

int32_t PipeMgr::setFrameInterval(
    SharedMediaEntity Entity,
    struct v4l2_subdev_frame_interval& frameInterval) {
  CAM_TRACE_CALL();

  std::shared_ptr<V4L2Subdevice> subdevice;
  struct media_entity_desc Entity_desc;
  std::vector<v4l2_fract> intervals;
  int status;
  string entityName;
  Entity->getDevice((std::shared_ptr<V4L2Device>&)subdevice);
  Entity->getEntityDesc(Entity_desc);

  entityName = Entity_desc.name;
  entityName = entityName + " :subdevice->SetFrameInterval";
  entityName =
      entityName +
      " (before) pad: " + std::to_string(frameInterval.pad) +
      " fps: " + std::to_string(frameInterval.interval.numerator) +
      "/" + std::to_string(frameInterval.interval.denominator);

  CAM_ULOGM_ASSERT(subdevice, "Get subdevice fail!");
  status = subdevice->SetFrameInterval(frameInterval);
  if (status != NSCam::toLiteral(EPipeMgr::NO_ERROR)) {
    LOGE("==%s(%d) failed==", __FUNCTION__, status);
    return status;
  }

  entityName =
      entityName +
      " => (after) pad: " + std::to_string(frameInterval.pad) +
      " fps: " + std::to_string(frameInterval.interval.numerator) +
      "/" + std::to_string(frameInterval.interval.denominator);
  LOGD("==%s==", entityName.c_str());

  return NSCam::toLiteral(EPipeMgr::NO_ERROR);
}

int32_t PipeMgr::setFrameInterval(SharedMediaEntity Entity,
                                  struct v4l2_subdev_format& Format,
                                  uint32_t fps,
                                  bool active) {
  CAM_TRACE_CALL();

  std::shared_ptr<V4L2Subdevice> subdevice;
  struct media_entity_desc Entity_desc;
  struct v4l2_subdev_frame_interval frame_intervals;
  frame_intervals.pad = 0;
  frame_intervals.interval.numerator = 0;
  frame_intervals.interval.denominator = 0;
  std::vector<v4l2_fract> intervals;
  int status;
  string entityName;
  Entity->getDevice((std::shared_ptr<V4L2Device>&)subdevice);
  Entity->getEntityDesc(Entity_desc);
  bool found = false;

  entityName = Entity_desc.name;
  entityName = entityName + " :subdevice->enumFrameIntervals";

  CAM_ULOGM_ASSERT(subdevice, "Get subdevice fail!");
  intervals = subdevice->enumFrameIntervals(
      Format.format.code, Format.format.width, Format.format.height);
  for (int i = 0; i < intervals.size(); i++) {
    DLOGD("[%s] i=%d, frameinterval %d/%d", __FUNCTION__, i,
          intervals[i].numerator, intervals[i].denominator);
    if ((intervals[i].denominator / intervals[i].numerator) == fps) {
      frame_intervals.pad = 0;
      frame_intervals.interval.numerator = intervals[i].numerator;
      frame_intervals.interval.denominator = intervals[i].denominator;
      DLOGD("[%s] result i=%d, frameinterval %d/%d", __FUNCTION__, i,
            frame_intervals.interval.numerator,
            frame_intervals.interval.denominator);
      entityName =
          entityName +
          " find result i=" + std::to_string(frame_intervals.pad) +
          ", frameinterval " +
          std::to_string(frame_intervals.interval.numerator) + "/" +
          std::to_string(frame_intervals.interval.denominator);
      found = true;
      break;
    }
  }

  if (!active) {
    v4l2_frame_interval_which(frame_intervals) = V4L2_SUBDEV_FORMAT_TRY;
  }

  entityName =
      entityName +
      ", (before) pad: " + std::to_string(frame_intervals.pad) +
      " fps: " + std::to_string(frame_intervals.interval.numerator) +
      "/" + std::to_string(frame_intervals.interval.denominator);

  if (!found) {
    LOGE("no match fps ==%s==", entityName.c_str());
    return NSCam::toLiteral(EPipeMgr::ERROR);
  }

  status = subdevice->SetFrameInterval(frame_intervals);

  entityName =
      entityName +
      " => (after) pad: " + std::to_string(frame_intervals.pad) +
      " fps: " + std::to_string(frame_intervals.interval.numerator) +
      "/" + std::to_string(frame_intervals.interval.denominator);
  LOGD("==%s==", entityName.c_str());
  LOGD("[%s:%d] fps=%d, which=%d format: code=0x%x, w=%d, h=%d", __FUNCTION__,
       frame_intervals.pad, fps, active, Format.format.code,
       Format.format.width, Format.format.height);

  if (status != NSCam::toLiteral(EPipeMgr::NO_ERROR)) {
    LOGE("setFrameInterval(%d) failed", status);
    return status;
  }

  return NSCam::toLiteral(EPipeMgr::NO_ERROR);
}

/**
 * Configure sensor seamless scenarios
 *
 * The scenarios that could be seamlessly switched between each other will
 * be described in SensorInfo.
 *
 * It is required to notify sensor all the scenarios that could be used to
 * switch in later operation during streaming.
 *
 * e.g. sensor mode [1] and support list [0, 3, 4, 5]
 * means it will be switched later in any transition of 1->3, 1->4, 1->0 or 1->5
 *
 * And the operation shall be done before sensor mode (mbus format) is set.
 *
 * @param[in] Entity: sensor subdevice shared media entity
 * @param[in] scenarios: the seamless switch scenarios a user expects to use
 * @return status code
 */
int32_t PipeMgr::setSensorSeamlessScenarios(SharedMediaEntity const& Entity,
                                            std::vector<uint32_t> scenarios) {
  CAM_TRACE_CALL();

  int32_t status = NSCam::toLiteral(EPipeMgr::NO_ERROR);
  std::shared_ptr<V4L2Subdevice> subdevice;
  struct media_entity_desc Entity_desc;
  string entityName;
  Entity->getDevice((std::shared_ptr<V4L2Device>&)subdevice);
  Entity->getEntityDesc(Entity_desc);
  entityName = Entity_desc.name;
  if (scenarios.size() == 0) {
    LOGW("no sensor(%s) support list", entityName.c_str());
    return status;
  }

  entityName = entityName + " :subdevice->setSensorSeamlessScenarios";
  LOGD("==%s==", entityName.c_str());
  struct mtk_seamless_target_scenarios sts;
  sts.count = scenarios.size();
  sts.target_scenario_ids = scenarios.data();
  struct v4l2_ext_control ext_ctrl {};
  ext_ctrl.id = V4L2_CID_SEAMLESS_SCENARIOS;
  ext_ctrl.size = sizeof(sts);
  ext_ctrl.ptr = reinterpret_cast<void*>(&sts);
  CAM_ULOGM_ASSERT(subdevice, "Get subdevice fail!");
  status = subdevice->SetControl(&ext_ctrl, -1);
  if (status != NSCam::toLiteral(EPipeMgr::NO_ERROR)) {
    LOGE("setControl(%s) failed(%s)",
         StringProvider::toString(ext_ctrl.id).c_str(), strerror(errno));
    return status;
  }

  return NSCam::toLiteral(EPipeMgr::NO_ERROR);
}

EPipeMgr PipeMgr::setRawPath(SharedMediaEntity entity,
                             MainStreamPathControl pathControl,
                             int32_t requestFd) {
  CAM_TRACE_CALL();

  SensorControl control{
      .id = V4L2_CID_MTK_CAM_RAW_PATH_SELECT,
      .value = NSCam::toLiteral(pathControl),
      .request_fd = requestFd,
  };

  EPipeMgr status = EPipeMgr(setControl(entity, control, false, true, false));
  if (status != EPipeMgr::NO_ERROR)
    LOGE("raw path select config error(%llu)", control.value);

  return status;
}

EPipeMgr PipeMgr::setBinSwitch(SharedMediaEntity entity,
                               BinSwitch binSwitch,
                               int32_t requestFd) {
  CAM_TRACE_CALL();

  SensorControl control{
      .id = V4L2_CID_MTK_CAM_BIN_LIMIT,
      .value = NSCam::toLiteral(binSwitch),
      .request_fd = requestFd,
  };

  EPipeMgr status = EPipeMgr(setControl(entity, control, false, true, false));
  if (status != EPipeMgr::NO_ERROR)
    LOGE("raw path select config error(%llu)", control.value);

  return status;
}

EPipeMgr PipeMgr::setFrameSyncSwitch(SharedMediaEntity entity,
                                     FrameSyncSwitch frameSyncSwitch,
                                     int32_t requestFd) {
  CAM_TRACE_CALL();

  SensorControl control{
      .id = V4L2_CID_MTK_CAM_FRAME_SYNC,
      .value = NSCam::toLiteral(frameSyncSwitch),
      .request_fd = requestFd,
  };

  EPipeMgr status = EPipeMgr(setControl(entity, control, false, false, true));
  if (status != EPipeMgr::NO_ERROR)
    LOGE("frame sync switch set(%llu) error with errorCode(%d)", control.value,
         NSCam::toLiteral(status));

  return status;
}

/**
 * Setup a subdevice format (v4l2_subdev_format)
 *
 * @param[in] subDevEntity: subdevice entity
 * @param[in] format: the format to configure
 * @return status code
 */
int32_t PipeMgr::setFormat(SharedMediaEntity subDevEntity,
                           struct v4l2_subdev_format& format,
                           std::string* debugMsg) {
  CAM_TRACE_CALL();

  std::shared_ptr<V4L2Subdevice> subDevice;
  struct media_entity_desc entityDesc;
  int32_t status;
  std::string entityName;

  subDevEntity->getDevice((std::shared_ptr<V4L2Device>&)subDevice);
  subDevEntity->getEntityDesc(entityDesc);

  entityName = entityDesc.name;
  entityName = entityName + ": ";

  std::stringstream __debugMsg;
  if (debugMsg)
    __debugMsg << "| [" << __FUNCTION__ << "] ";
  __debugMsg << entityName.c_str();
  __debugMsg << "(" << format.format.width << "x" << format.format.height <<
  ", 0x" << std::setfill('0') << std::setw(8) << std::hex <<
  format.format.code << ") pad(" << format.pad << ") colorspace(" <<
  format.format.colorspace << ") ";

  if (debugMsg)
    debugMsg->append(__debugMsg.str());
  else
    LOGD("%s", __debugMsg.str().c_str());

  CAM_ULOGM_ASSERT(subDevice, "Get subDevice fail!");
  status = subDevice->SetFormat(format);
  if (status != NSCam::toLiteral(EPipeMgr::NO_ERROR)) {
    LOGE("set format failed(%s)", strerror(errno));
    return status;
  }

  return status;
}

/**
 * Query a video device capability (v4l2_capability)
 *
 * @param[in] videoDevEntity: the video device (media entity) to query from
 * @return status code
 */
int32_t PipeMgr::queryCapability(SharedMediaEntity videoDevEntity) {
  CAM_TRACE_CALL();

  int32_t status = NSCam::toLiteral(EPipeMgr::NO_ERROR);
  std::shared_ptr<V4L2VideoNode> videoNode;
  struct media_entity_desc entityDesc;
  struct v4l2_capability cap;
  std::string entityName;

  LOGV("%s", __FUNCTION__);

  videoDevEntity->getDevice((std::shared_ptr<V4L2Device>&)videoNode);
  videoDevEntity->getEntityDesc(entityDesc);

  entityName = entityDesc.name;
  entityName = entityName + " :videoNode->QueryCap";

  LOGV("==%s==", entityName.c_str());
  CLEAR(cap);

  CAM_ULOGM_ASSERT(videoNode, "Get videoNode fail!");
  status = videoNode->QueryCap(&cap);
  if (status != NSCam::toLiteral(EPipeMgr::NO_ERROR)) {
    LOGE("QueryCap Error");
    return status;
  }
  LOGV("cap.device_caps : 0x%08x", cap.device_caps);
  LOGV("cap.capabilities : 0x%08x", cap.capabilities);

  return status;
}

/**
 * Enumerate frame size of a video device
 *
 * @param[in] frameSize: container to store query frame size result
 * @return status code
 */
int32_t PipeMgr::enumFrameSize(SharedMediaEntity videoDevEntity,
                               struct v4l2_frmsizeenum& frameSize) {
  int32_t status = NSCam::toLiteral(EPipeMgr::NO_ERROR);
  std::shared_ptr<V4L2VideoNode> videoNode;
  struct media_entity_desc entityDesc;
  std::string entityName;

  LOGV("%s", __FUNCTION__);

  videoDevEntity->getDevice((std::shared_ptr<V4L2Device>&)videoNode);
  videoDevEntity->getEntityDesc(entityDesc);

  entityName = entityDesc.name;
  entityName = entityName + " :videoNode->EnumFrameSizes";
  LOGD("==%s==", entityName.c_str());

  CAM_ULOGM_ASSERT(videoNode, "Get videoNode fail!");
  status = videoNode->EnumFrameSizes(&frameSize);
  if (status != NSCam::toLiteral(EPipeMgr::NO_ERROR)) {
    LOGE("EnumFrameSizes Error");
  }

  return status;
}

/**
 * Get format of a video device (V4L2Format)
 *
 * @param[in] videoDevEntity: the video device (media entity) to setup
 * @return status code
 */
int32_t PipeMgr::getFormat(SharedMediaEntity videoDevEntity, V4L2Format& fmt) {
  int32_t status = NSCam::toLiteral(EPipeMgr::NO_ERROR);
  std::shared_ptr<V4L2VideoNode> videoNode;
  struct media_entity_desc entityDesc;

  videoDevEntity->getDevice((std::shared_ptr<V4L2Device>&)videoNode);
  videoDevEntity->getEntityDesc(entityDesc);

  LOGV("%s :videoNode->GetFormat", entityDesc.name);
  status = videoNode->GetFormat(&fmt);
  if (status != NSCam::toLiteral(EPipeMgr::NO_ERROR)) {
    LOGE("GetFormat Error");
    return status;
  }

  return status;
}

/**
 * Setup format of a video device (V4L2Format)
 *
 * @param[in] videoDevEntity: the video device (media entity) to setup
 * @return status code
 */
int32_t PipeMgr::setFormat(SharedMediaEntity videoDevEntity,
                           V4L2Format& v4l2_fmt) {
  CAM_TRACE_CALL();

  int32_t status = NSCam::toLiteral(EPipeMgr::NO_ERROR);
  std::shared_ptr<V4L2VideoNode> videoNode;
  struct media_entity_desc entityDesc;
  std::string entityName;
  int32_t request_fd = v4l2_fmt.RequestFd();

  videoDevEntity->getDevice((std::shared_ptr<V4L2Device>&)videoNode);
  videoDevEntity->getEntityDesc(entityDesc);
  CAM_ULOGM_ASSERT(videoNode, "Get videoNode fail!");

  entityName = entityDesc.name;
  entityName = entityName + " :videoNode->TryFormat";
  LOGV("%s(%ux%u, %s)", entityName.c_str(), v4l2_fmt.Width(), v4l2_fmt.Height(),
       FormatToString(v4l2_fmt.PixelFormat()).c_str());
  status = videoNode->TryFormat(&v4l2_fmt);
  if (status != NSCam::toLiteral(EPipeMgr::NO_ERROR)) {
    LOGE("TryFormat Error");
    return status;
  }

  entityName = entityDesc.name;
  entityName = entityName + " (";
  entityName = entityName + v4l2_fmt.Msg();

  v4l2_fmt.SetRequestFd(request_fd);
  LOGD("%s(%dx%d) requestFd(%d)", entityName.c_str(), v4l2_fmt.Width(),
       v4l2_fmt.Height(), v4l2_fmt.RequestFd());
  status = videoNode->SetFormat(v4l2_fmt);
  if (status != NSCam::toLiteral(EPipeMgr::NO_ERROR)) {
    LOGE("SetFormat Error");
    return status;
  }

  V4L2Format v4l2_tmp_fmt;
  status = videoNode->GetFormat(&v4l2_tmp_fmt);
  if (status != NSCam::toLiteral(EPipeMgr::NO_ERROR)) {
    LOGE("GetFormat Error");
    return status;
  }

  enum v4l2_buf_type buffer_type = videoNode->GetBufferType();
  if (!v4l2_type_is_meta(buffer_type)) {
    LOGD("%s => %s)", entityName.c_str(), v4l2_tmp_fmt.Msg().c_str());
  } else {
    LOGD("size %d, fourcc: %s, field: %d, request_fd: %d",
         v4l2_tmp_fmt.SizeImage(0),
         FormatToString(v4l2_tmp_fmt.PixelFormat()).c_str(),
         v4l2_tmp_fmt.Field(), request_fd);
  }

  return status;
}

/**
 * Try format of a video device (V4L2Format)
 *
 * @param[in] videoDevEntity: the video device (media entity) to setup
 * @return status code
 */
int32_t PipeMgr::tryFormat(SharedMediaEntity videoDevEntity,
                           V4L2Format& v4l2_fmt) {
  CAM_TRACE_CALL();

  int32_t status = NSCam::toLiteral(EPipeMgr::NO_ERROR);
  std::shared_ptr<V4L2VideoNode> videoNode;
  struct media_entity_desc entityDesc;
  std::string entityName;

  videoDevEntity->getDevice((std::shared_ptr<V4L2Device>&)videoNode);
  videoDevEntity->getEntityDesc(entityDesc);
  CAM_ULOGM_ASSERT(videoNode, "Get videoNode fail!");

  entityName = entityDesc.name;
  entityName = entityName + " (";
  entityName = entityName + v4l2_fmt.Msg();
  status = videoNode->TryFormat(&v4l2_fmt);
  if (status != NSCam::toLiteral(EPipeMgr::NO_ERROR)) {
    LOGE("TryFormat Error");
    return status;
  }

  enum v4l2_buf_type buffer_type = videoNode->GetBufferType();
  if (!v4l2_type_is_meta(buffer_type)) {
    LOGD("%s => %s)", entityName.c_str(), v4l2_fmt.Msg().c_str());
  } else {
    LOGD("size %d, fourcc: %s, field: %d", v4l2_fmt.SizeImage(0),
         FormatToString(v4l2_fmt.PixelFormat()).c_str(), v4l2_fmt.Field());
  }

  return status;
}

/**
 * Setup crop area of a video device
 *
 * @param[in] videoDevEntity: the video device (media entity) to setup
 * @return status code
 */
int32_t PipeMgr::setCrop(SharedMediaEntity videoDevEntity,
                         struct v4l2_selection& crop) {
  int32_t status = NSCam::toLiteral(EPipeMgr::NO_ERROR);
  std::shared_ptr<V4L2VideoNode> videoNode;
  struct media_entity_desc entityDesc;

  LOGV("%s", __FUNCTION__);

  videoDevEntity->getDevice((std::shared_ptr<V4L2Device>&)videoNode);
  videoDevEntity->getEntityDesc(entityDesc);

  LOGV("%s x/y/w/h/fd: %d/%d/%d/%d/%d", entityDesc.name, crop.r.left,
       crop.r.top, crop.r.width, crop.r.height, crop.reserved[0]);
  CAM_ULOGM_ASSERT(videoNode, "Get videoNode fail!");
  status = videoNode->SetSelection(crop);
  if (status != NSCam::toLiteral(EPipeMgr::NO_ERROR)) {
    LOGE("SetCrop Error:%d", status);
    return status;
  }

  return status;
}
/**
 * Setup buffer of a video device
 *
 * @param[in] videoNode: the video device to setup buffer
 * @param[in] memoryType: buffer memory type, currently support MMAP only
 * @param[in] pool: buffer pool to store all the buffer being setup
 * @return status code
 */
int32_t PipeMgr::setupBuffer(V4L2VideoNode& videoNode,
                             const struct media_entity_desc& entityDesc,
                             enum v4l2_memory memoryType,
                             V4L2BufferPool& pool) {
  int32_t status = NSCam::toLiteral(EPipeMgr::NO_ERROR);
  struct v4l2_fmtdesc fmtdesc;
  std::string entityName;
  uint8_t bufNum;

  if (pool.streamInfo) {
    bufNum = pool.streamInfo->pool.bufNum;
    LOGD("%s bufNum(%u)",
      StringProvider::toString(*pool.streamInfo).c_str(), bufNum);
  } else {
    bufNum = bufNum_;
    LOGD("bufNum(%u)", bufNum);
  }

  // do nothing if memory type is neither memory mapping nor
  // DMA shared buffer I/O
  if (memoryType != V4L2_MEMORY_MMAP && memoryType != V4L2_MEMORY_DMABUF)
    return -1;

  entityName = entityDesc.name;
  entityName = entityName + " :RequestBuffers";
  LOGD("==%s==", entityName.c_str());

  {
    CAM_TRACE_NAME(entityName.c_str());
    int numbuf = videoNode.RequestBuffers(bufNum, memoryType);
    if (numbuf < bufNum) {
      LOGW("%s  got less buffers than requested! %d < %d", entityDesc.name,
           numbuf, bufNum);
      return -ENOMEM;
    }
  }

  pool.bufPool.clear();
  for (int bufindex = 0; bufindex < bufNum; bufindex++) {
    entityName = entityDesc.name;
    entityName = entityName + " :QueryBuffer";
    LOGV("==%s==", entityName.c_str());
    CAM_TRACE_NAME(entityName.c_str());
    V4L2Buffer buf;
    status = videoNode.QueryBuffer(bufindex, memoryType, &buf);
    if (status != NSCam::toLiteral(EPipeMgr::NO_ERROR)) {
      LOGE("QueryBuffer Error");
      return status;
    }

    pool.bufPool.push_back(buf);

    if (memoryType == V4L2_MEMORY_MMAP) {
      entityName = entityDesc.name;
      entityName = entityName + " :MapMemory";
      LOGD("==%s==", entityName.c_str());
      status =
          videoNode.MapMemory(bufindex, PROT_READ | PROT_WRITE, MAP_SHARED,
                               &pool.streamInfo->pool.mappedBufPool);
      if (status != NSCam::toLiteral(EPipeMgr::NO_ERROR)) {
        LOGE("MapMemory Error");
        return status;
      }

      LOGD("Map index %d, VA %p, length %d", bufindex,
           pool.streamInfo->pool.mappedBufPool[bufindex], buf.Length(0));
    }
  }

  pool.nextAvailableIdx = 0;
  return status;
}

/**
 * Un-map a list of buffers of a video device
 *
 * @param[in] videoDevEntity: the video device (media entity) to un-map buffer
 * @param[in] mappedBuf: the mapped buffer list
 * @return statuc code
 */
int32_t PipeMgr::unmapBuffer(SharedMediaEntity videoDevEntity,
                             std::vector<void*> mappedBuf) {
  int32_t status = NSCam::toLiteral(EPipeMgr::NO_ERROR);
  std::shared_ptr<V4L2VideoNode> videoNode;
  videoDevEntity->getDevice((std::shared_ptr<V4L2Device>&)videoNode);
  CAM_ULOGM_ASSERT(videoNode, "Get videoNode fail!");
  std::string devName = videoNode->Name();

  LOGD("%s", __FUNCTION__);
  LOGD("videoNode name %s", devName.c_str());

  for (int bufindex = 0; bufindex < mappedBuf.size(); bufindex++) {
    LOGD("==== %s UnapMemory", devName.c_str());
    LOGD("Unmap index %d, VA %p", bufindex, mappedBuf[bufindex]);
    status = videoNode->UnmapMemory(bufindex, mappedBuf);
    if (status != NSCam::toLiteral(EPipeMgr::NO_ERROR))
      LOGE("UnapMemory Error");
  }

  LOGD("VideoNodeUnmapMem end");
  return status;
}

/**
 * Release buffers of a video device
 *
 * @param[in] videoDevEntity: the video device (media entity) to release buffers
 * @param[in] memoryType: buffer memory type
 * @return statuc code
 */
int32_t PipeMgr::releaseBuffer(V4L2VideoNode& videoNode,
                               const struct media_entity_desc& entityDesc,
                               enum v4l2_memory memoryType) {
  int32_t status = videoNode.RequestBuffers(0, memoryType);
  if (status != NSCam::toLiteral(EPipeMgr::NO_ERROR))
    LOGE("node(%s) releaseBuffer failed", entityDesc.name);

  return status;
}

/**
 * Buffer dump switch
 *
 */
bool PipeMgr::isBufferDumpEnable(bool getprop) {
  if (getprop) {
    int32_t enable = NSCam::Utils::Properties::property_get_int32(
      "vendor.debug.camera.pipemgr.bufdump", 0);

    return enable > 0 ? true : false;
  } else {
    return mIsBufferDumpEnable > 0 ? true : false;
  }
}

/**
 * Batch time switch for slow motion
 *
 */
bool PipeMgr::isBatchTimeEnable() {
  int32_t enable = NSCam::Utils::Properties::property_get_int32(
      "vendor.debug.camera.pipemgr.batchtime", 1);

  return enable > 0 ? true : false;
}

/**
 * Forced time shared enable
 *
 */
bool PipeMgr::forcedTimesharedCamEnable() {
  int32_t enable = NSCam::Utils::Properties::property_get_int32(
      "vendor.camera.pipemgr.forcedtimesharing", 0);

  return enable > 0 ? true : false;
}

/**
 * Buffer dump folder check
 *
 */
#define SAVE_PATH "/data/vendor/raw/"
bool PipeMgr::isDumpFolderExist() {
  struct stat st = {0};
  if (stat(SAVE_PATH, &st) == -1)
    return false;

  return true;
}

/**
 * Check if underlying feature is hdr sensor
 *
 */
bool PipeMgr::isHdrSensor(uint32_t sensorId) {
  const auto featureID(featureId_[isp7::SensorId(sensorId)] & VHDR_MASK);

  if (featureID >= EFeatureId::STAGGER_2_EXPOSURE_LE_SE &&
      featureID <= EFeatureId::STAGGER_3_EXPOSURE_SE_ME_LE) {
    return true;
  }

  return false;
}

/**
 * Check if underlying sensorpipe feature is m-stream
 *
 */
bool PipeMgr::isMstream(uint32_t sensorId) {
  const auto featureID(featureId_[isp7::SensorId(sensorId)] & VHDR_MASK);

  if (featureID >= EFeatureId::MSTREAM_NE_SE &&
      featureID <= EFeatureId::MSTREAM_SE_NE) {
    return true;
  }

  return false;
}

/**
 * Check if underlying sensorpipe feature is slow motion
 *
 */
bool PipeMgr::isSlowMotion(uint32_t sensorId) {
  const auto featureID(featureId_[isp7::SensorId(sensorId)]);

  if (featureID >= EFeatureId::HIGHFPS_2_SUBSAMPLE &&
      featureID <= EFeatureId::HIGHFPS_32_SUBSAMPLE) {
    return true;
  }

  return false;
}

/**
 * Check if underlying sensorpipe feature is hdr
 *
 */
bool PipeMgr::isHdrRawPipe(uint32_t rawPipeId) {
  if (rawPipeFeatureId_[rawPipeId] >= (EFeatureId::STAGGER_2_EXPOSURE_LE_SE) &&
      rawPipeFeatureId_[rawPipeId] <=
          (EFeatureId::STAGGER_3_EXPOSURE_SE_ME_LE)) {
    return true;
  }

  return false;
}

/**
 * Check if underlying feature is mstream
 *
 */
bool PipeMgr::isMstreamRawPipe(uint32_t rawPipeId) {
  if (rawPipeFeatureId_[rawPipeId] >= (EFeatureId::MSTREAM_NE_SE) &&
      rawPipeFeatureId_[rawPipeId] <= (EFeatureId::MSTREAM_SE_NE)) {
    return true;
  }

  return false;
}

bool PipeMgr::isM2M(uint32_t sensorId) {
  const auto id = isp7::SensorId(sensorId);

  if ((uint64_t)featureId_[id] & OFFLINE_M2M_MASK) {
    return true;
  }

  return false;
}

/**
 * Dump switch for AF calibration
 *
 */
bool PipeMgr::isAfDumpEnable() {
  int32_t enable = NSCam::Utils::Properties::property_get_int32(
      "vendor.debug.camera.afdump", 0);

  return enable > 0 ? true : false;
}

bool PipeMgr::saveBufToFile(char const* const fname,
                            uint8_t* const buf,
                            uint32_t const size) {
  int nw, cnt = 0;
  uint32_t written = 0;
  int ret = true;

  LOGD("(name, buf, size) = (%s, %d)", fname, size);
  // LOG_INF("opening file [%s]", fname);
  int openFd = ::open(fname, O_RDWR | O_CREAT, 0660);
  if (openFd < 0) {
    LOGE("failed to create file [%s]", fname);
    return false;
  }
  FileDescriptor fd(openFd);

  // LOG_INF("writing %d bytes to file [%s]", size, fname);
  while (written < size) {
    nw = ::write(fd.get(), buf + written, size - written);
    if (nw < 0) {
      LOGE("failed to write to file [%s]", fname);
      ret = false;
      break;
    }
    written += nw;
    cnt++;
  }

  ::fsync(fd.get());

  return ret;
}

void PipeMgr::dump() const {
    if (requestLicenseMgr_)
      requestLicenseMgr_->dump();
}

void PipeMgr::dumpBuffer(std::string const& entityName,
                         std::shared_ptr<V4L2VideoNode> const& videoNode,
                         std::vector<void*> const& mapBuf,
                         int outBufIndex) {
  int32_t status = NSCam::toLiteral(EPipeMgr::NO_ERROR);
  std::string name;
  V4L2Format v4l2_fmt;

  status = videoNode->GetFormat(&v4l2_fmt);
  if (status != NSCam::toLiteral(EPipeMgr::NO_ERROR)) {
    LOGE("GetFormat(dump buffer) Error");
    return;
  }
  // dump file
  name = entityName.substr(14, std::string::npos);
  std::replace(name.begin(), name.end(), '-', '_');
  LOGD("==%s== :dump file, idx:%d", entityName.c_str(), outBufIndex);
  char filename[256];
  static int tmpFileCounter = 0;
  if (outBufIndex >= 0 && !name.empty()) {
    struct stat st = {0};
    char* vaddr = reinterpret_cast<char*>(mapBuf[outBufIndex]);
    LOGD("map va %p value %d %d", mapBuf[outBufIndex], vaddr[0], vaddr[1]);

    enum v4l2_buf_type buffer_type = videoNode->GetBufferType();

    if (!mIsDumpFolderExist) {
      int ret = mkdir(SAVE_PATH, 0770);

      if (ret != 0 && errno != EEXIST) {
        LOGD("creating path fail errno: %d", errno);
        return;
      }
      LOGD("creating path: %s, ret:%d, errno:%d", SAVE_PATH, ret, errno);
    }

    const uint32_t fourcc = v4l2_fmt.PixelFormat();
    if (!v4l2_type_is_meta(buffer_type)) {
      if (snprintf(filename, sizeof(filename),
               SAVE_PATH "p1_%s_%d_%d_%dx%d_%d_4cc_" \
               V4L2_FOURCC_SPECIFIERS ".raw", name.c_str(),
               tmpFileCounter, outBufIndex, v4l2_fmt.Width(), v4l2_fmt.Height(),
               v4l2_fmt.BytesPerLine(0), V4L2_FOURCC_ARGS(fourcc)) < 0)
        LOGE("snprintf return negative value");
    } else {
      if (snprintf(filename, sizeof(filename), SAVE_PATH "p1_%s_%d_%d_%d.raw",
               name.c_str(), tmpFileCounter, outBufIndex,
               v4l2_fmt.SizeImage(0)) < 0)
        LOGE("snprintf return negative value");
    }

    LOGD("Camsys %s: %d saveBufToFile to %s", name.c_str(), outBufIndex,
         filename);
    if (saveBufToFile(filename,
                      reinterpret_cast<unsigned char*>(mapBuf[outBufIndex]),
                      v4l2_fmt.SizeImage(0) * v4l2_fmt.NumPlane()) == false) {
      LOGE("P1 %s: fail saveBufToFile", name.c_str());
    }
  }
  tmpFileCounter++;
}

void PipeMgr::printResource(const string& prefix, const string& type,
    uint32_t sensorScenario, uint32_t worstSensorScenario,
    const struct mtk_cam_resource& resource) {
  const auto& sensorResource(resource.sensor_res);
  const auto& rawResource(resource.raw_res);

  CAM_ULOGM_ASSERT(LIKELY(resource.sink_fmt),
    "invalid sink format, please check it");

  LOGD_P(prefix.c_str(),
    "[%s] camsysResource scenario(%u) worstScenario(%u) grabWindow(%ux%u) "
    "interval(%u/%u) hblank(%u) vblank(%u) pixelRate(%llu) "
    "custPixelRate(%llu) driverBufferedPixelRate(%llu) feature(%u) "
    "strategy(%u) rawNum(M/m/u:%u/%u/%u) bin(%u) pathSel(%u) pixelMode(%u) "
    "throughput(%llu) hwMode(%lld) imgWorkingBufSize(%u)",
    type.c_str(),
    sensorScenario, worstSensorScenario,
    resource.sink_fmt->width,
    resource.sink_fmt->height,
    sensorResource.interval.numerator,
    sensorResource.interval.denominator,
    sensorResource.hblank, sensorResource.vblank,
    sensorResource.pixel_rate, sensorResource.cust_pixel_rate,
    sensorResource.driver_buffered_pixel_rate,
    rawResource.feature,
    rawResource.strategy, rawResource.raw_max, rawResource.raw_min,
    rawResource.raw_used, rawResource.bin, rawResource.path_sel,
    rawResource.pixel_mode, rawResource.throughput, rawResource.hw_mode,
    rawResource.img_wbuf_size);
}

/**
 * Subscribe event from a video device
 *
 * @param[in] subDevice: the subdevice to subscribe event
 * @param[in] event: the event to subscribe
 * @return status code
 */
int32_t PipeMgr::subscribeEvent(
  V4L2Device& subDevice,
  const struct media_entity_desc& entityDesc,
  int event) {
  int32_t status = NSCam::toLiteral(EPipeMgr::NO_ERROR);
  status = subDevice.SubscribeEvent(event);
  if (status != NSCam::toLiteral(EPipeMgr::NO_ERROR)) {
    LOGE("%s failed event(0x%x) err(%d)", entityDesc.name, event, status);
    return status;
  }

  LOGD("%s success event(0x%x)", entityDesc.name, event);

  return status;
}

/**
 * Un-subscribe a video device event
 *
 * @param[in] subDevice: the subdevice to un-subscribe event from
 * @param[in] event: the event to un-subscribe
 * @return status code
 */
int32_t PipeMgr::unsubscribeEvent(
  V4L2Device& subDevice,
  const struct media_entity_desc& entityDesc,
  int event) {
  int32_t status = subDevice.UnsubscribeEvent(event);
  if (status != NSCam::toLiteral(EPipeMgr::NO_ERROR)) {
    LOGE("%s failed event(0x%x) err(%d)", entityDesc.name, event, status);
    return status;
  }

  LOGD("%s success event(0x%x)", entityDesc.name, event);

  return 0;
}

/**
 * Un-subscribe all events by sensor pipe
 *
 * @param[in] sensorId: sensor id of the pipe
 * @return status code
 */
int32_t PipeMgr::unsubscribeAllEvents(PipeStream& pipeStream) {
  // unsubscribe event
  auto engine = pipeStream.getEngine();

  std::shared_ptr<V4L2Device> subDevice;
  struct media_entity_desc entityDesc;
  engine->getDevice((std::shared_ptr<V4L2Device>&)subDevice);
  engine->getEntityDesc(entityDesc);
  CAM_ULOGM_ASSERT(engine, "get engine(%s) failed", engine->getName());

  return unsubscribeEvent(*subDevice, entityDesc, V4L2_EVENT_ALL);
}

/**
 * Start streaming of a video device
 *
 * @param[in] videoDevEntity: the video device (media entity) to start streaming
 * @return status code
 */
int32_t PipeMgr::streamOn(
  V4L2VideoNode& videoNode, const struct media_entity_desc& entityDesc) {
  CAM_TRACE_NAME((std::string(entityDesc.name) + ".streamOn").c_str());

  LOGV("videoNode(%s) name(%s)", videoNode.Name().c_str(), entityDesc.name);

  int32_t status = videoNode.Start();
  CAM_ULOGM_ASSERT(
    LIKELY(status == NSCam::toLiteral(EPipeMgr::NO_ERROR)),
    "stream on %s failed", entityDesc.name);

  return status;
}

/**
 * Stop streaming of a video device
 *
 * @param[in] videoDevEntity: the video device (media entity) to stop streaming
 * @return status code
 */
int32_t PipeMgr::streamOff(
  V4L2VideoNode& videoNode, const struct media_entity_desc& entityDesc) {
  CAM_TRACE_NAME((std::string(entityDesc.name) + ".streamOff").c_str());

  DLOGD("%s +", entityDesc.name);

  int32_t status = videoNode.Stop();
  if (UNLIKELY(status != NSCam::toLiteral(EPipeMgr::NO_ERROR))) {
    LOGE("stream off videoNode(%s) failed", entityDesc.name);
  }

  DLOGD("%s -", entityDesc.name);

  return status;
}

/**
 * bind a PipeStream instance to a m2m pipeline by m2m id.
 * if a bound PipeStream exists, return it directly.
 * Otherwise empty shared_ptr is returned.
 *
 * @param[in] m2mId: the m2m pipeline Id of a RawPipe
 * @return a PipeStream instance on success; otherwise empty shared_ptr
 * is returned.
 */
std::shared_ptr<PipeStream> PipeMgr::bind(int32_t m2mId,
                                          EngineType engineType) {
  std::lock_guard<std::mutex> _l(pipeStreamsLock_);
  return bindLocked(m2mId, engineType);
}

std::shared_ptr<PipeStream> PipeMgr::bindLocked(int32_t m2mId,
                                                EngineType engineType) {
  // return the bound PipeStream directly
  auto search = boundM2mPipeStreams_.find(m2mId);
  if (search != boundM2mPipeStreams_.end()) {
    return search->second;
  }

  // return error if there is no spare PipeStream
  if (sparePipeStreams_.empty()) {
    LOGE("there is no spare PipeStream to be paired and activated.");
    return nullptr;
  }

  // bind spare PipeStream to the corresponding SensorPipe
  std::shared_ptr<PipeStream> pipeStream;
  for (auto it = sparePipeStreams_.begin(); it != sparePipeStreams_.end();) {
    // skip if the engine type is not expected
    if ((*it)->getEngineType() != engineType) {
      ++it;
      continue;
    }

    // found PipeStream matching engineType
    pipeStream = *it;
    sparePipeStreams_.erase(it);
    break;
  }

  // return error if there is no PipeStream matching engineType
  if (!pipeStream) {
    LOGE("there is no PipeStream matching engineType(%s)",
         StringProvider::toString(engineType).c_str());
    return nullptr;
  }

  boundM2mPipeStreams_[m2mId] = pipeStream;

  LOGD(
      "PipeStream engine(%s) -> RawPipe(%d)",
      pipeStream->getEngine()->getName(), m2mId);

  return pipeStream;
}

/**
 * bind a PipeStream instance to a sensor by sensorId.
 * if a bound PipeStream exists, return it directly.
 * Otherwise empty shared_ptr is returned.
 *
 * @param[in] sensorId: the sensor Id of a sensorPipe
 * @return a PipeStream instance on success; otherwise empty shared_ptr
 * is returned.
 */
std::shared_ptr<PipeStream> PipeMgr::bind(isp7::SensorId sensorId,
                                          uint32_t pipelineSchema,
                                          ChannelId channelId,
                                          EngineType engineType) {
  CAM_TRACE_NAME("PipeMgr.bind");

  std::lock_guard<std::mutex> _l(pipeStreamsLock_);
  return bindLocked(sensorId, pipelineSchema, channelId, engineType);
}

std::shared_ptr<PipeStream> PipeMgr::bindLocked(isp7::SensorId sensorId,
                                                uint32_t pipelineSchema,
                                                ChannelId channelId,
                                                EngineType engineType) {
  // return the bound PipeStream directly
  {
    auto pipeStreams = boundPipeStreams_.find(sensorId);
    if (pipeStreams != boundPipeStreams_.end()) {
      auto search = pipeStreams->second.find(channelId);
      if (search != pipeStreams->second.end())
        return search->second;
    }
  }

  // return error if there is no spare PipeStream
  if (sparePipeStreams_.empty()) {
    LOGE("there is no spare PipeStream to be paired and activated.");
    return nullptr;
  }

  // bind spare PipeStream to the corresponding SensorPipe
  std::vector<std::shared_ptr<PipeStream>> pipeStreams;
  for (auto it = sparePipeStreams_.begin(); it != sparePipeStreams_.end();) {
    // skip if the engine type is not expected
    if ((*it)->getEngineType() != engineType) {
      ++it;
      continue;
    }

    // meta data could merely use non-reserved camsv engines
    if (channelId >= CHANNEL_ID_PDAF_START && channelId < CHANNEL_ID_PDAF_END &&
        (*it)->getEngineType() == CAMSV &&
        (*it)->getEngineId() < std::stoi(kDefs_.kUserspaceCAMSVStartingID)) {
      ++it;
      continue;
    }

    // found PipeStream(s) matching engineType
    pipeStreams.push_back(*it);
    it = sparePipeStreams_.erase(it);
  }

  // return error if there is no PipeStream matching engineType
  if (pipeStreams.empty()) {
    LOGE("there is no PipeStream matching engineType(%s)",
         StringProvider::toString(engineType).c_str());
    return nullptr;
  }

  // choose PipeStream that has allocated kernel working buffer if available
  std::shared_ptr<PipeStream> pipeStream;
  for (auto&& p : pipeStreams) {
    if (p->getKernelWorkingBufferSize()) {
      pipeStream = std::move(p);
      break;
    }
  }

  // no PipeSteram has allocated kernel working buffer,
  // choose the front one directly
  if (!pipeStream)
    pipeStream = std::move(pipeStreams.front());

  boundPipeStreams_[sensorId][channelId] = pipeStream;

  // return unused PipeStream(s) back to spare list
  for (auto&& p : pipeStreams) {
    if (!p)
      continue;

    sparePipeStreams_.push_front(std::move(p));
  }
  pipeStreams.clear();

  // set pipeline schema to PipeStream
  pipeStream->setPipelineSchema(pipelineSchema);

  const auto& sensorPipe(getSensorPipe(sensorId, pipelineSchema));
  LOGD(
      "PipeStream engine(%s) -> SensorPipe(%s) with sensorId(%d) channelId(%d) "
      "schema(0x%x)",
      pipeStream->getEngine()->getName(),
      sensorPipe->getSensorInterface()->getName(), sensorId,
      channelId,
      pipelineSchema);

  auto tag =
    std::string(pipeStream->getEngine()->getName()) + "->" +
    sensorPipe->getSensor()->getName();
  CAM_TRACE_NAME(tag.c_str());

  return pipeStream;
}

/**
 * unbind all PipeStream instances to a sensor by sensorId.
 *
 * @param[in] sensorId: the sensor Id of a sensorPipe
 * @return true on success or do nothing; otherwise return false.
 */
bool PipeMgr::unbind(isp7::SensorId sensorId,
                     ChannelId channelId,
                     EngineType engineType,
                     int32_t requestFd) {
  CAM_TRACE_NAME("PipeMgr.unbind");

  std::lock_guard<std::mutex> _l(pipeStreamsLock_);

  auto pipeStreams = boundPipeStreams_.find(sensorId);

  // do nothing if no bound PipeStream with sensorId
  if (pipeStreams == boundPipeStreams_.end()) {
    LOGW("there is no bound PipeStream for sensorId(%u)",
         NSCam::toLiteral(sensorId));
    return true;
  }

  // unbound PipeStream with sensorId and move them back to spare list
  auto search = pipeStreams->second.find(channelId);
  if (search != pipeStreams->second.end()) {
    auto sensorPipe =
      getSensorPipe(sensorId, search->second->getPipelineSchema());
    const std::string_view seninfName(
        sensorPipe->getSensorInterface()->getName()),
        engineName(search->second->getEngine()->getName());
    const CamsysTopology camsysTopology =
        buildCamsysTopology(*sensorPipe, *search->second, channelId);

    // disable link between seninf and engine
    int status = mtkV4l2Cam_->disableLink(mediaIdx_, seninfName, engineName,
                                          camsysTopology, requestFd);
    CAM_ULOGM_ASSERT(status >= 0, "disable link failed from %*s to %*s: %s",
                     static_cast<int>(engineName.length()), engineName.data(),
                     static_cast<int>(seninfName.length()), seninfName.data(),
                     strerror(-status));

    // reset pipeline schema to PipeStream
    search->second->setPipelineSchema(PipelineSchema::NONE);

    sparePipeStreams_.push_front(search->second);
    // erase unbound PipeStream from the bound list
    pipeStreams->second.erase(search);

    LOGD(
        "PipeStream engine(%*s) -X-> SensorPipe(%*s) "
        "with sensorId(%d)",
        static_cast<int>(engineName.length()), engineName.data(),
        static_cast<int>(seninfName.length()), seninfName.data(), sensorId);

    auto tag =
      std::string(engineName) + "-X->" + sensorPipe->getSensor()->getName();
    CAM_TRACE_NAME(tag.c_str());

    return true;
  }

  LOGE(
      "cannot find sensorId(%u) channelId(%d) engineType(%s) from the bound "
      "list",
      NSCam::toLiteral(sensorId), channelId,
      StringProvider::toString(engineType).c_str());
  return false;
}

/**
 * unbind all PipeStream instances by m2mId.
 *
 * @param[in] sensorId: the sensor Id of a sensorPipe
 * @return true on success or do nothing; otherwise return false.
 */
bool PipeMgr::unbind(uint32_t m2mId) {
  std::lock_guard<std::mutex> _l(pipeStreamsLock_);

  auto search = boundM2mPipeStreams_.find(m2mId);

  // do nothing if no bound PipeStream with sensorId
  if (search == boundM2mPipeStreams_.end()) {
    LOGW("there is no bound PipeStream for m2mId(%u)", m2mId);
    return true;
  }

  const std::string_view engineName(search->second->getEngine()->getName());

  // unbound PipeStream with sensorId and move them back to spare list
  auto sensorPipe = rawPipes_.at(m2mId);

  sparePipeStreams_.push_front(search->second);
  // erase unbound PipeStream from the bound list
  boundM2mPipeStreams_.erase(search);

  LOGD(
      "PipeStream engine(%*s) -X-> RawPipe(%d)",
      static_cast<int>(engineName.length()), engineName.data(), m2mId);

  return true;
}

/**
 * find a bound PipeStream instance by sensorId.
 * if a bound PipeStream exists, return it directly.
 * Otherwise empty shared_ptr is returned.
 *
 * @param[in] sensorId: the sensor Id of a sensorPipe
 * @return a PipeStream instance on success; otherwise empty shared_ptr
 * is returned.
 */
std::shared_ptr<PipeStream> PipeMgr::find(isp7::SensorId sensorId,
                                          ChannelId channelId) {
  std::lock_guard<std::mutex> _l(pipeStreamsLock_);

  // return the bound PipeStream
  auto pipeStreams = boundPipeStreams_.find(sensorId);
  if (pipeStreams != boundPipeStreams_.end()) {
    auto search = pipeStreams->second.find(channelId);
    if (search != pipeStreams->second.end())
      return search->second;
  }

  // otherwise, an empty shared_ptr is returned
  return nullptr;
}

/**
 * find a PipeStream instance by engineType.
 * please note this is a specific-purpose API designed for
 * querying capabilities and CANNOT be used for configure(),
 * since the returned PipeStream instance is from either
 * spare or active PipeStream lists.
 *
 * @param[in] engineType: the engine type of a PipeStream
 * @return a PipeStream instance on success; otherwise empty shared_ptr
 * is returned.
 */
std::shared_ptr<PipeStream> PipeMgr::find(EngineType engineType) {
  std::lock_guard<std::mutex> _l(pipeStreamsLock_);

  // find from the bound Pipestream list
  for (const auto& [_, pipeStreams] : boundPipeStreams_) {
    for (const auto& [_, pipeStream] : pipeStreams) {
      if (pipeStream->getEngineType() == engineType)
        return pipeStream;
    }
  }

  // find from the spare PipeStream list
  for (auto&& pipeStream : sparePipeStreams_) {
    if (pipeStream->getEngineType() == engineType)
      return pipeStream;
  }

  // otherwise, an empty shared_ptr is returned
  return nullptr;
}

/**
 * find a bound PipeStream instance by m2mId.
 * if a bound PipeStream exists, return it directly.
 * Otherwise empty shared_ptr is returned.
 *
 * @param[in] m2mId: the m2m Id of a RawPipe
 * @return a PipeStream instance on success; otherwise empty shared_ptr
 * is returned.
 */
std::shared_ptr<PipeStream> PipeMgr::find(uint32_t m2mId) {
  std::lock_guard<std::mutex> _l(pipeStreamsLock_);

  // return the bound PipeStream
  auto search = boundM2mPipeStreams_.find(m2mId);
  if (search != boundM2mPipeStreams_.end())
      return search->second;

  // otherwise, an empty shared_ptr is returned
  return nullptr;
}

/**
 * Check if need spare pipestream  by comparing current and future deployment
 *
 * @param[in] futureDeployment: the deployment in the future after configure()
 * @return need spare pipe amount
 */
int32_t PipeMgr::needSparePipe(
    std::shared_ptr<ICamsysDeployment> const& futureDeployment) {
  int32_t needSpare = 0;
  // since MW may configure in a very early stage and it doesn't
  // mean a switch request
  if (camsysDeploy_) {
    // being aware of switch by getConfigureSensor()
    const auto& currentSensorSet = camsysDeploy_->getConfigureSensor();
    const auto& futureSensorSet = futureDeployment->getConfigureSensor();

    if (currentSensorSet != futureSensorSet) {
      // 1. find if need spare in future sensor set
      for (auto& sensorId : futureSensorSet) {
        LOGD("sensorid:%d", sensorId);
        const auto pipelines(futureDeployment->dyna_cast()->getPipelines());
        // is not keep or sensor-only, spare it
        for (const auto& pipeline : pipelines)
          // 2. find the one need spare pipestream and count in
          if (pipeline && pipeline->getSensorId() == sensorId) {
            pipeline->dump();
            // keep or sensor-only pipeline doesn't need spare pipestream
            if (!pipeline->isKeep() && pipeline->getStreamInfo().size() > 0)
              needSpare++;
            else
              continue;
          }
      }

      // TODO(rawpipe): add logic for rawpipe
      // 1. find if need spare in future rawpipe set by m2mid
    }
  }

  return needSpare;
}

/**
 * Try to spare unused pipestream by comparing current and future deployment
 *
 * @param[in] futureDeployment: the deployment in the future after configure()
 * @param[in] requestFd: request fd for dynamic link disabling
 */
void PipeMgr::trySparePipe(
    std::shared_ptr<ICamsysDeployment> const& futureDeployment,
    int32_t requestFd) {
  CAM_TRACE_CALL();

  // since MW may configure in a very early stage and it doesn't
  // mean a switch request
  if (camsysDeploy_) {
    int32_t needSparePipeCnt = needSparePipe(futureDeployment);
    int32_t sparePipeCnt = 0;

    if (!needSparePipeCnt) {
      LOGD("no need to spare pipestream");
      return;
    }

    // being aware of switch by getConfigureSensor()
    const auto& currentSensorSet = camsysDeploy_->getConfigureSensor();
    const auto& futureSensorSet = futureDeployment->getConfigureSensor();

    if (currentSensorSet != futureSensorSet) {
      // policy to use disposable first then spare one
      // if disposable: unbind first

      // 1. find spare in current sensor set by comparing to future sensor set
      for (auto& sensorId : currentSensorSet) {
        // not containing in future sensor set, spare it
        if (std::find(futureSensorSet.begin(), futureSensorSet.end(),
                      sensorId) == futureSensorSet.end()) {
          const auto& pipeline = camsysDeploy_->dyna_cast()->getPipeline(
              sensorId, CHANNEL_ID_IMG0);

          // 2. find the one willing to be spare and unbind the pipestream from
          // it
          if (pipeline) {
            auto pipeStream =
                find(isp7::SensorId(sensorId), CHANNEL_ID_IMG0);

            if (pipeStream) {
              // mark it sensor switching
              pipeStream->switching(true);
              // spare it (link will be disabled in unbind)
              unbind(isp7::SensorId(sensorId),
                     pipeline->getChannelId(),
                     pipeline->getEngineType(),
                     requestFd);
              sparePipeCnt++;
            }
          }

          // 3. unbind the pipestreams used for meta
          for (int ch = CHANNEL_ID_PDAF_END - 1; ch >= CHANNEL_ID_PDAF_START;
               ch--) {
            const auto& slavePipeline =
                camsysDeploy_->dyna_cast()->getPipeline(sensorId, ch);
            if (slavePipeline->getSensorId() != NO_SENSOR) {
              auto slavePipestream =
                  find(isp7::SensorId(sensorId), (ChannelId)ch);

              if (slavePipestream) {
                // spare it (link will be disabled in unbind)
                unbind(isp7::SensorId(sensorId),
                       slavePipeline->getChannelId(),
                       slavePipeline->getEngineType(),
                       requestFd);
                sparePipeCnt++;
                LOGD("unbind meta pipestream sensor id:%d channel id:%d",
                     sensorId, slavePipeline->getChannelId());
              }
            }
          }
        }
      }
    }
    LOGD("need:%d unbind:%d sparePipeStreams size(%zu)", needSparePipeCnt,
         sparePipeCnt, sparePipeStreams_.size());
  }
}

/**
 * Try build sensor
 *
 * Do sensor try work during tryBuild stage
 *
 * @param[in] sensorInfo: sensor configuration information
 * @param[out] format: fill subdev format out for later pipeline config
 * @param[out] buildStatus: sensor's try build status
 * @return status code
 */
int32_t PipeMgr::tryBuildSensor(PipelineDeployment& pipeline,
                                struct v4l2_subdev_format& format,
                                PipelineDeployStatus& buildStatus) {
  CAM_TRACE_CALL();

  int32_t status = NSCam::toLiteral(EPipeMgr::NO_ERROR);

  const auto& sensorInfo = pipeline.getSensorInfo();
  const ChannelId channelId = pipeline.getChannelId();
  const uint32_t pipelineSchema = pipeline.getPipelineSchema();
  const uint32_t sensorId = sensorInfo.id;

  // format negotiation
  format.which = V4L2_SUBDEV_FORMAT_TRY;
  format.format.width = sensorInfo.size.w;
  format.format.height = sensorInfo.size.h;
  int32_t formatCode = getSensorMbusCode(sensorInfo.sensorScenario, sensorId);
  if (formatCode < NSCam::toLiteral(EPipeMgr::NO_ERROR)) {
    buildStatus.insert(std::make_pair(pipeline.getUid(),
                                      std::make_tuple(NO_SENSOR, -1, -EINVAL)));
    return NSCam::toLiteral(EPipeMgr::ERROR);
  }
  format.format.code = formatCode;
  format.format.field = V4L2_FIELD_NONE;

  auto sensorPipe = getSensorPipe(sensorId, pipelineSchema);
  const auto sensor = sensorPipe->getSensor();
  const auto seninf = sensorPipe->getSensorInterface();

  // check test pattern
  SensorControl control;
  if (sensorInfo.sensorMode == TEST_PATTERN)
    control = {.id = V4L2_CID_TEST_PATTERN, .value = 1ULL};
  else if (sensorInfo.sensorMode == STAGGER_TEST_PATTERN)
    control = {.id = V4L2_CID_TEST_PATTERN, .value = 2ULL};
  else if (sensorInfo.sensorMode == PDAF_TEST_PATTERN)
    control = {.id = V4L2_CID_TEST_PATTERN, .value = 3ULL};
  else if (sensorInfo.sensorMode == EXT_ISP_TEST_PATTERN)
    control = {.id = V4L2_CID_TEST_PATTERN, .value = 4ULL};
  else if (sensorInfo.sensorMode == RAW_AND_W_TEST_PATTERN)
    control = {.id = V4L2_CID_TEST_PATTERN, .value = 5ULL};

  {
    CAM_TRACE_NAME("tryTestPattern");
    if (control.id >= V4L2_CID_BASE)
      setControl(seninf, control, false, true, true);
  }

  std::unique_ptr<std::string, std::function<void(std::string*)>> debugMsg(
    new std::string, [](auto&& ptr) {
      LOGD_P("tryBuildSensor", "%s", ptr->c_str());
      delete ptr; });

  auto continueIfSetFormartFailed = [&](uint32_t padNumber, auto&& subdev,
                                        auto&& format) {
    CAM_TRACE_NAME((std::string("setFormat ") + subdev->getName()).c_str());
    format.pad = padNumber;
    status = setFormat(subdev, format, debugMsg.get());
    if (status != NSCam::toLiteral(EPipeMgr::NO_ERROR)) {
      LOGE_P("tryBuildSensor", "setFormat to %s failed", subdev->getName());
      return true;
    }
    return false;
  };

  // set format (sensor, seninf)
  if (sensorInfo.sensorMode == NORMAL) {
    // sensor
    if (continueIfSetFormartFailed(0, sensor, format)) {
      buildStatus.insert(std::make_pair(pipeline.getUid(),
                                        std::make_tuple(sensorId, -1, status)));
      return status;
    }
  }

  // seninf
  if (continueIfSetFormartFailed(0, seninf, format)) {
    buildStatus.insert(std::make_pair(pipeline.getUid(),
                                      std::make_tuple(sensorId, -1, status)));
    return status;
  }

  // update format for meta channels
  setMetaSize(channelId, sensorInfo, format);

  if (continueIfSetFormartFailed(channelId, seninf, format)) {
    buildStatus.insert(std::make_pair(pipeline.getUid(),
                                      std::make_tuple(sensorId, -1, status)));
    return status;
  }

  return status;
}

/**
 * try build isp pipeline
 *
 * @param[in] pipeline: pipeline deployment with configuration param
 * @param[in] format: subdev format from sensor
 * @param[in] m2m: whether the pipeline is m2m or not
 * @param[out] resultDeployment: CamsysDeployment try build result deployment
 * @param[out] resourceStatus: CamsysDeployment try build result feedback code
 * @param[out] buildStatus: pipeline build status
 * @return status code
 */
int32_t PipeMgr::tryBuildPipeline(PipelineDeployment& pipeline,
                                  struct v4l2_subdev_format& format,
                                  bool m2m,
                                  ICamsysDeployment& resultDeployment,
                                  int32_t& resourceStatus,
                                  PipelineDeployStatus& buildStatus) {
  CAM_TRACE_CALL();

  int32_t status = NSCam::toLiteral(EPipeMgr::NO_ERROR);
  struct mtk_cam_resource camsysResource;
  int64_t worstCaseFeatureId = EFeatureId::NORMAL_FEATURE;
  int64_t realCaseFeatureId  = EFeatureId::NORMAL_FEATURE;

  const uint32_t pipelineSchema = pipeline.getPipelineSchema();
  const auto sensorId = isp7::SensorId(pipeline.getSensorId());
  auto sensorPipe = getSensorPipe(sensorId, pipelineSchema);
  const auto sensor = sensorPipe->getSensor();
  const auto seninf = sensorPipe->getSensorInterface();

  // find() a pipestream for try build
  auto pipeStream = find(pipeline.getEngineType());
  if (!pipeStream) {
    LOGE("cannot find PipeStream with sensorId(%u)", sensorId);
    buildStatus.insert(std::make_pair(pipeline.getUid(),
                                      std::make_tuple(sensorId, -1, -EINVAL)));
    return NSCam::toLiteral(EPipeMgr::ERROR);
  }

  // single stream case
  std::stringstream debugMsg;

  debugMsg << "build pipeline: sensorId(" << sensorId << ") ";

  // get sensor information (sensor id, sensor size and sensor mode)
  const auto& sensorInfo = pipeline.getSensorInfo();

  const auto[ scenarioId, fps, vblank, hblank,
              pixelRate, custPixelRate, grabWindowWidth, grabWindowHeight ] =
      sensorPipe->getSensorStaticInformation(
        sensorInfo.worstSensorScenario != SENSOR_SCENARIO_ID_NONE ?
        sensorInfo.worstSensorScenario :
        sensorInfo.sensorScenario,
        status);
  if (UNLIKELY(status != NSCam::toLiteral(EPipeMgr::NO_ERROR))) {
    LOGE("get sensor static information failed(%d)", status);
    buildStatus.insert(std::make_pair(pipeline.getUid(),
                                      std::make_tuple(sensorId, -1, status)));
    return status;
  }

  const EngineType engineType = pipeline.getEngineType();
  const ChannelId channelId = pipeline.getChannelId();
  const auto[ rawMinNum, rawMaxNum ] = pipeline.getRawNum();
  const int binSwitch = pipeline.getBinSwitch();
  const int pixelMode = pipeline.getPixelMode();
  const PDEInfo pdeinfo = pipeline.getPDEUsage();
  const ResourceStrategy resourceStrategy = pipeline.getResourceStrategy();

  // generate Camsys topology set
  const CamsysTopology camsysTopology =
      buildCamsysTopology(*sensorPipe, *pipeStream, channelId);

  // prepare result deployment
  std::shared_ptr<IPipelineDeployment> resultPipelinedeploy =
      resultDeployment.getPipeline(sensorId, channelId);
  resultPipelinedeploy->setSensor(sensorInfo);
  resultPipelinedeploy->setChannelId(channelId);

  // PDE: check pde sensor size and try the meta size
  if (engineType == RAW) {
    PDEInfo resultpdeinfo;
    resultpdeinfo.supported = false;
    resultpdeinfo.pdo_max_size = 0;
    if (pdeinfo.supported) {
      if (max_pdo_size_ && max_pdi_size_) {
        tryPDEInformation(pipeStream->getEngine(), resultpdeinfo);
        DLOGD("PDE: set resultPipedeploy PDEUsage");
      } else {
        DLOGD("PDE: the PDE sensor is not ready");
      }
    }
    resultPipelinedeploy->setPDEUsage(resultpdeinfo);
  }

  // link setup
  auto isLinkError = [&](int32_t status, const auto& source, const auto& sink) {
    if (status < 0) {
      LOGE("setup link %*s->%*s failed", static_cast<int>(source.length()),
           source.data(), static_cast<int>(sink.length()), sink.data());
      buildStatus.insert(std::make_pair(
          pipeline.getUid(), std::make_tuple(sensorId, -1, -EINVAL)));
      return true;
    }
    return false;
  };

  // sensor -> seninf
  if (sensorInfo.sensorMode == NORMAL) {
    DLOGD("setup link sensor->seninf");
    status = mtkV4l2Cam_->setupLink(mediaIdx_, camsysTopology.sensor,
                                    camsysTopology.seninf, camsysTopology);
    if (isLinkError(status, camsysTopology.sensor, camsysTopology.seninf))
      return status;
  }

  // no need for setup link for seninf -> engine

  struct v4l2_subdev_frame_interval frameInterval {
    .reserved[0] = V4L2_SUBDEV_FORMAT_TRY
  };

  // try and set sensor hblank/vblank/fps
  if (sensorInfo.sensorMode == NORMAL && engineType == EngineType::RAW) {
    if (!sensorInfo.seamlessScenarios.empty()) {
      std::stringstream debugMsg;
      debugMsg << "sensorScenario(" << sensorInfo.sensorScenario
               << ") supported scenario( ";
      for (const auto scenario : sensorInfo.seamlessScenarios)
        debugMsg << scenario << " ";
      debugMsg << ")";
      DLOGD("%s", debugMsg.str().c_str());
    }

    if (sensorInfo.fps > 0) {
      status = setFrameInterval(sensor, format, sensorInfo.fps, false);
      if (status != NSCam::toLiteral(EPipeMgr::NO_ERROR)) {
        buildStatus.insert(std::make_pair(
            pipeline.getUid(), std::make_tuple(sensorId, -1, status)));
        return status;
      }
    }

    status = getFrameIntervals(sensor, frameInterval);
    if (status != NSCam::toLiteral(EPipeMgr::NO_ERROR)) {
      LOGE("getFrameIntervals(%d) failed", status);
      buildStatus.insert(std::make_pair(pipeline.getUid(),
                                        std::make_tuple(sensorId, -1, status)));
      return status;
    }

    // initialize sensor resource configuration
    auto& sensorResource(camsysResource.sensor_res);
    sensorResource.interval = frameInterval.interval;
    sensorResource.hblank = hblank;
    sensorResource.vblank = vblank;
    sensorResource.pixel_rate = pixelRate;
    sensorResource.cust_pixel_rate = custPixelRate;
  }

  debugMsg << "isM2M(" << m2m << ") ";

  SensorInfo& resultInfo = resultPipelinedeploy->getSensorInfo();
  resultInfo = sensorInfo;

  // set format (engine)
  // NOTE: format negotiation happens here
  format.pad = 0;
  status = setFormat(pipeStream->getEngine(), format);
  if (status != NSCam::toLiteral(EPipeMgr::NO_ERROR)) {
    LOGE("set format to engine(%s) failed, please check resource plan",
         pipeStream->getEngine()->getName());
    buildStatus.insert(std::make_pair(pipeline.getUid(),
                                      std::make_tuple(sensorId, -1, status)));
    return status;
  }

  if (engineType == EngineType::RAW) {
    uint32_t exposureAmount = 1;

    if (sensorInfo.sensorMode == STAGGER_TEST_PATTERN) {
      realCaseFeatureId = EFeatureId::STAGGER_3_EXPOSURE_LE_ME_SE;
    } else if (sensorInfo.sensorMode == EXT_ISP_TEST_PATTERN) {
      realCaseFeatureId = EFeatureId::EXT_ISP_CUS_1;
    } else if (sensorInfo.sensorMode == RAW_AND_W_TEST_PATTERN) {
      realCaseFeatureId = EFeatureId::WITH_W_CHANNEL;
    } else {
      FeatureResult result;
      decideFeature(realCaseFeatureId, sensorInfo.sensorScenario,
                    sensorPipe, sensorInfo, m2m, result, &debugMsg);
      realCaseFeatureId = std::get<1>(result);

      // get worst-case sensor scenario if exists
      if (sensorInfo.worstSensorScenario != SENSOR_SCENARIO_ID_NONE) {
        decideFeature(worstCaseFeatureId, sensorInfo.worstSensorScenario,
                      sensorPipe, sensorInfo, m2m, result, &debugMsg);
        worstCaseFeatureId = std::get<1>(result);
      }
    }

    debugMsg << "worstCaseFeature(0x" << std::hex << worstCaseFeatureId << ") "
             << "realCaseFeature(0x" << std::hex << realCaseFeatureId << ") ";

    // fill the format negotiation result into the result pipeline deployment
    resultInfo.size.w = format.format.width;
    resultInfo.size.h = format.format.height;
    if (sensorInfo.fps > 0) {
      resultInfo.fps =
          frameInterval.interval.denominator / frameInterval.interval.numerator;
    }

    // raise sensor change flag if sensor format changes
    if (resultInfo.size.w != sensorInfo.size.w ||
        (sensorInfo.fps > 0 && resultInfo.fps != sensorInfo.fps)) {
      resourceStatus |= 1 << RESULT_ID_SENSOR_FORMAT_CHANGE;
    }

    LOGD("sensor size(%d,%d=>%d,%d) fps(%u=>%u) changes(%s )",
         sensorInfo.size.w, sensorInfo.size.h, resultInfo.size.w,
         resultInfo.size.h, sensorInfo.fps, resultInfo.fps,
         StringProvider::toString(resourceStatus).c_str());

    const auto& sensorResource(camsysResource.sensor_res);
    auto& rawResource(camsysResource.raw_res);

    // to avoid modifiy the seninf's source pad format, which is used for
    // format negotiation,
    // create a copy of seninf's source pad format, modify its width and height
    // with sensor scenario's grab window width and height,
    // and then pass it to engine's sink pad format it bound to
    auto formatForResourceCalculation   = format.format;
    formatForResourceCalculation.width  = grabWindowWidth;
    formatForResourceCalculation.height = grabWindowHeight;
    camsysResource.sink_fmt = &formatForResourceCalculation;

    // initialize hardware engine resource configuration
    rawResource.feature = getFeatureId(
      sensorInfo.worstSensorScenario != SENSOR_SCENARIO_ID_NONE ?
      worstCaseFeatureId : realCaseFeatureId, pipelineSchema);
    rawResource.strategy = resourceStrategy;
    rawResource.raw_max = rawMaxNum == 0 ? MTK_CAM_RESOURCE_DEFAULT : rawMaxNum;
    rawResource.raw_min = rawMinNum == 0 ? MTK_CAM_RESOURCE_DEFAULT : rawMinNum;
    rawResource.bin = binSwitch;
    rawResource.path_sel = MTK_CAM_RESOURCE_DEFAULT;
    rawResource.pixel_mode = pixelMode;
    rawResource.hw_mode = sensorInfo.hwMode;
    rawResource.img_wbuf_size     = MTK_CAM_RESOURCE_DEFAULT;

    printResource(PipeMgr::TRY_BUILD, PipeMgr::USER_SETTING,
                  sensorInfo.sensorScenario,
                  sensorInfo.worstSensorScenario, camsysResource);

    struct v4l2_ext_control ext_ctrl {
      .id = V4L2_CID_MTK_CAM_RAW_RESOURCE_CALC, .size = sizeof(camsysResource),
      .ptr = &camsysResource
    };

    {
      CAM_TRACE_NAME("rawResourceCalc");
      // NOTE: resource calculation happens in this step
      status = tryControl(pipeStream->getEngine(), &ext_ctrl);
      if (status != NSCam::toLiteral(EPipeMgr::NO_ERROR)) {
        LOGE("tryControl(%s) failed",
             StringProvider::toString(ext_ctrl.id).c_str());
        buildStatus.insert(
          std::make_pair(pipeline.getUid(),
          std::make_tuple(sensorId, -1, status)));
        return status;
      }
    }

    printResource(PipeMgr::TRY_BUILD, PipeMgr::DRIVER_REPORT,
                  sensorInfo.sensorScenario,
                  sensorInfo.worstSensorScenario, camsysResource);

    // fill the number of RAW reousrce the driver needed
    resultPipelinedeploy->dyna_cast()->setRawUsedNum(rawResource.raw_used);
    // fill the pixel mode the driver needed
    resultPipelinedeploy->setPixelMode(PixelMode(rawResource.pixel_mode));
    // fill the bin the driver needed
    resultPipelinedeploy->setBinSwitch(BinSwitch(rawResource.bin));
    // fill the strategy the driver needed
    resultPipelinedeploy->setResourceStrategy(
      ResourceStrategy(rawResource.strategy));
    // fill the buffered pixel rate the driver needed
    resultPipelinedeploy->setBufferedPixelRate(
      sensorResource.driver_buffered_pixel_rate);
  }

  // raise resource change flag if sensor format changes
  if (resultInfo.size.w != sensorInfo.size.w &&
      !(resourceStatus & (1 << RESULT_ID_SENSOR_FORMAT_CHANGE))) {
    resultInfo.size.w = format.format.width;
    resultInfo.size.h = format.format.height;
    resourceStatus |= 1 << RESULT_ID_RESOURCE_CHANGE;
  }

  // stream output format
  auto& streamInfo = pipeline.getStreamInfo();

  LOGD("engine size(%d,%d=>%d,%d) streamInfo count(%zu) changes(%s )",
       sensorInfo.size.w, sensorInfo.size.h, resultInfo.size.w,
       resultInfo.size.h, streamInfo.size(),
       StringProvider::toString(resourceStatus).c_str());

  // stream outputs
  // NOTE: newly added node(s) ID must conform with
  // the camsys's format negotiation protocol.
  std::vector<StreamInfo> resultStreamInfos;
  for (const auto& info : streamInfo) {
    StreamInfo resultNodeInfo;

    switch (info.nodeId) {
      case NODE_ID_MAIN_STREAM:
      case NODE_ID_RAWI_2:
      case NODE_ID_YUVO_1:
      case NODE_ID_YUVO_2:
      case NODE_ID_YUVO_3:
      case NODE_ID_YUVO_4:
      case NODE_ID_YUVO_5:
      case NODE_ID_DRZS4NO_1:
      case NODE_ID_DRZS4NO_2:
      case NODE_ID_DRZS4NO_3:
      case NODE_ID_RZH1N2TO_1:
      case NODE_ID_RZH1N2TO_2:
      case NODE_ID_RZH1N2TO_3:
      case NODE_ID_SVIMGO_1:
      case NODE_ID_SVIMGO_2: {
        const auto featureId(camsysResource.raw_res.feature);
        V4L2Format streamFormat;

        // raw engine's source pad
        format.pad = getRawPad(info.nodeId);
        format.which = V4L2_SUBDEV_FORMAT_TRY;
        format.format.width = info.size.w;
        format.format.height = info.size.h;
        format.format.field = V4L2_FIELD_NONE;

// TODO(MTK): move to the camsys driver's userspace header or somewhere
#define v4l2_subdev_format_raw_resource(x, addr)                          \
  do {                                                                    \
    (x).reserved[1] =                                                     \
        ((reinterpret_cast<uintptr_t>(addr) >> 32) & 0xFFFFFFFF);         \
    (x).reserved[2] = ((reinterpret_cast<uintptr_t>(addr)) & 0xFFFFFFFF); \
  } while (0)

        v4l2_subdev_format_raw_resource(format, &camsysResource);
#undef v4l2_subdev_format_raw_resource

        resultNodeInfo.nodeId = info.nodeId;
        resultNodeInfo.pool.bufNum = info.pool.bufNum;

        auto streamEntity = pipeStream->getStream(info.nodeId);
        if (!streamEntity) {
          buildStatus.insert(std::make_pair(
              pipeline.getUid(), std::make_tuple(sensorId, -1, -EINVAL)));
          LOGE("[%s] get stream failed",
               StringProvider::toString(info.nodeId).c_str());
          return NSCam::toLiteral(EPipeMgr::ERROR);
        }

        // NOTE: since engine has enough knowledge from its source and sink
        // pad format,
        status = setFormat(pipeStream->getEngine(), format);
        if (status != NSCam::toLiteral(EPipeMgr::NO_ERROR)) {
          buildStatus.insert(std::make_pair(
              pipeline.getUid(), std::make_tuple(sensorId, -1, status)));
          LOGE("[%s] set format failed",
               StringProvider::toString(info.nodeId).c_str());
          continue;
        }

        // sink pad (node)
        // query capability
        queryCapability(streamEntity);
        // query format
        queryFormat(info.nodeId);

        // config format
        streamFormat.SetType(getBufType(streamEntity));
        streamFormat.SetWidth(format.format.width);
        streamFormat.SetHeight(format.format.height);
        streamFormat.SetBytesPerLine(info.stride, 0);
        const uint32_t imageSize = format.format.width * format.format.height;
        if (UNLIKELY(streamFormat.SizeImage(0) != 0)) {
          LOGW("[%s] overwrite sizeImage from %u to %u",
            StringProvider::toString(info.nodeId).c_str(),
            streamFormat.SizeImage(0), imageSize);
        }
        streamFormat.SetSizeImage(imageSize, 0);
        streamFormat.SetFeatureId(featureId);

        uint32_t pixelFormat = getPixelFormat(info.imageFormat);

        if (pixelFormat != eImgFmt_UNKNOWN)
          streamFormat.SetPixelFormat(pixelFormat);

        status = tryFormat(streamEntity, streamFormat);
        if (status != NSCam::toLiteral(EPipeMgr::NO_ERROR)) {
          LOGE("[%s] try format failed",
               StringProvider::toString(info.nodeId).c_str());
          buildStatus.insert(std::make_pair(
              pipeline.getUid(), std::make_tuple(sensorId, -1, status)));
          continue;
        }

        resultNodeInfo.size.w = streamFormat.Width();
        resultNodeInfo.size.h = streamFormat.Height();

        // TODO(MTK): support multiplane
        resultNodeInfo.stride = streamFormat.BytesPerLine(0);
        resultNodeInfo.sizeImage = streamFormat.SizeImage(0);

        resultNodeInfo.imageFormat = info.imageFormat;
        resultNodeInfo.rawFormat = info.rawFormat;
        resultNodeInfo.ratio = 0;
        resultNodeInfo.validFrame = 0;
        resultStreamInfos.push_back(resultNodeInfo);
        resultPipelinedeploy->setStream(resultStreamInfos);

        // raise format change flag if node format changes
        if (resultNodeInfo.size.w != info.size.w ||
            resultNodeInfo.size.h != info.size.h ||
            resultNodeInfo.stride != info.stride)
          resourceStatus |= 1 << RESULT_ID_NODE_FORMAT_CHANGE;

        LOGD(
            "node(%s) size(%d,%d=>%d,%d) sizeImage(%u=>%u) stride(%u=>%u) " \
            " changes(%s )",
            StringProvider::toString(info.nodeId).c_str(),
            info.size.w, info.size.h,
            resultNodeInfo.size.w, resultNodeInfo.size.h,
            info.sizeImage, resultNodeInfo.sizeImage,
            info.stride, resultNodeInfo.stride,
            StringProvider::toString(resourceStatus).c_str());
        break;
      }
      case NODE_ID_SV_MAIN_STREAM: {
        V4L2Format streamFormat;

        format.pad = 1;
        format.which = V4L2_SUBDEV_FORMAT_TRY;
        format.format.width = info.size.w;
        format.format.height = info.size.h;
        format.format.field = V4L2_FIELD_NONE;

        resultNodeInfo.nodeId = info.nodeId;

        auto streamEntity = pipeStream->getStream(info.nodeId);
        if (!streamEntity) {
          buildStatus.insert(std::make_pair(
              pipeline.getUid(), std::make_tuple(sensorId, -1, -EINVAL)));
          return NSCam::toLiteral(EPipeMgr::ERROR);
        }

        status = setFormat(pipeStream->getEngine(), format);
        if (status != NSCam::toLiteral(EPipeMgr::NO_ERROR)) {
          buildStatus.insert(std::make_pair(
              pipeline.getUid(), std::make_tuple(sensorId, -1, status)));
          continue;
        }

        // config format
        streamFormat.SetType(getBufType(streamEntity));
        streamFormat.SetWidth(info.size.w);
        streamFormat.SetHeight(info.size.h);
        streamFormat.SetBytesPerLine(info.stride, 0);
        streamFormat.SetSizeImage(info.size.w * info.size.h, 0);

        uint32_t pixelFormat = getPixelFormat(info.imageFormat);

        if (pixelFormat)
          streamFormat.SetPixelFormat(pixelFormat);

        status = tryFormat(streamEntity, streamFormat);
        if (status != NSCam::toLiteral(EPipeMgr::NO_ERROR)) {
          buildStatus.insert(std::make_pair(
              pipeline.getUid(), std::make_tuple(sensorId, -1, status)));
          continue;
        }
        resultNodeInfo.size.w = streamFormat.Width();
        resultNodeInfo.size.h = streamFormat.Height();

        resultNodeInfo.stride = streamFormat.BytesPerLine(0);
        resultNodeInfo.sizeImage = streamFormat.SizeImage(0);
        resultNodeInfo.imageFormat = info.imageFormat;
        resultNodeInfo.rawFormat = info.rawFormat;
        resultNodeInfo.ratio = 0;
        resultNodeInfo.validFrame = 0;
        resultStreamInfos.push_back(resultNodeInfo);
        resultPipelinedeploy->setStream(resultStreamInfos);

        if (resultNodeInfo.size.w != info.size.w ||
            resultNodeInfo.size.h != info.size.h ||
            resultNodeInfo.stride != info.stride)
          resourceStatus |= 1 << RESULT_ID_NODE_FORMAT_CHANGE;

        LOGD(
            "node(%s) size(%d,%d=>%d,%d) stride(%d) sizeImage(%d) "
            "changes(%s )",
            StringProvider::toString(info.nodeId).c_str(), info.size.w,
            info.size.h, resultNodeInfo.size.w, resultNodeInfo.size.h,
            resultNodeInfo.stride, resultNodeInfo.sizeImage,
            StringProvider::toString(resourceStatus).c_str());
        break;
      }
      default: {
        LOGW("Node(%s) is not supported",
             StringProvider::toString(info.nodeId).c_str());
        break;
      }
    }
  }

  LOGD("%s changes(%s )", debugMsg.str().c_str(),
       StringProvider::toString(resourceStatus).c_str());

  return status;
}

/**
 * Config sensor
 *
 * Do sensor configuration work during config stage
 *
 * @param[in] pipeline: the camsys deployment to be built
 * @param[in]: requestFd:
 * @param[out] format: fill subdev format out for later pipeline config
 * @return status code
 */
int32_t PipeMgr::configSensor(std::shared_ptr<PipelineDeployment> pipeline,
                              int32_t requestFd,
                              struct v4l2_subdev_format& format) {
  CAM_TRACE_CALL();

  int32_t status = NSCam::toLiteral(EPipeMgr::NO_ERROR);

  const auto& sensorInfo = pipeline->getSensorInfo();
  const EngineType engineType = pipeline->getEngineType();
  const ChannelId channelId = pipeline->getChannelId();
  const uint32_t pipelineSchema = pipeline->getPipelineSchema();
  const uint32_t sensorId = sensorInfo.id;
  bool bypassSet =
      (channelId >= CHANNEL_ID_PDAF_START && channelId < CHANNEL_ID_PDAF_END)
          ? true
          : false;

  /**
   * sensor format shall be ALWAYS synced with pipeline so the format
   * is required to be filled everytime even sensor config is bypassed.
   */
  format.which = V4L2_SUBDEV_FORMAT_ACTIVE;
  format.format.width = sensorInfo.size.w;
  format.format.height = sensorInfo.size.h;
  format.format.code = getSensorMbusCode(sensorInfo.sensorScenario, sensorId);
  format.format.field = V4L2_FIELD_NONE;

  if (requestFd >= 0)
    v4l2_subdev_format_request_fd(format) = requestFd;

  if (sensorInfo.bypass) {
    // update format for meta channels
    setMetaSize(channelId, sensorInfo, format);
    return status;
  }

  auto sensorPipe = getSensorPipe(sensorId, pipelineSchema);
  const auto sensor = sensorPipe->getSensor();
  const auto seninf = sensorPipe->getSensorInterface();

  // check test pattern
  SensorControl control;
  if (sensorInfo.sensorMode == TEST_PATTERN)
    control = {.id = V4L2_CID_TEST_PATTERN, .value = 1ULL};
  else if (sensorInfo.sensorMode == STAGGER_TEST_PATTERN)
    control = {.id = V4L2_CID_TEST_PATTERN, .value = 2ULL};
  else if (sensorInfo.sensorMode == PDAF_TEST_PATTERN)
    control = {.id = V4L2_CID_TEST_PATTERN, .value = 3ULL};
  else if (sensorInfo.sensorMode == EXT_ISP_TEST_PATTERN)
    control = {.id = V4L2_CID_TEST_PATTERN, .value = 4ULL};
  else if (sensorInfo.sensorMode == RAW_AND_W_TEST_PATTERN)
    control = {.id = V4L2_CID_TEST_PATTERN, .value = 5ULL};

  if (control.id >= V4L2_CID_BASE)
    setControl(seninf, control, false, true, true);

  std::unique_ptr<std::string, std::function<void(std::string*)>> debugMsg(
    new std::string, [](auto&& ptr) {
      LOGD_P("configSensor", "%s", ptr->c_str());
      delete ptr; });

  auto continueIfSetFormartFailed = [&](uint32_t padNumber, auto&& subdev,
                                        auto&& format) {
    CAM_TRACE_NAME((std::string("setFormat ") + subdev->getName()).c_str());
    format.pad = padNumber;
    status = setFormat(subdev, format, debugMsg.get());
    if (status != NSCam::toLiteral(EPipeMgr::NO_ERROR)) {
      LOGE_P("configSensor", "setFormat to %s failed", subdev->getName());
      return true;
    }
    return false;
  };

  // set format (sensor, seninf)
  if (sensorInfo.sensorMode == NORMAL &&
      (engineType == EngineType::RAW ||
       engineType == EngineType::CAMSV) &&
      bypassSet == false) {
    /**
     * sensor seamless support scenarios
     * the support list needs to be set befor sensor mode work correctly.
     */
    setSensorSeamlessScenarios(sensor, sensorInfo.seamlessScenarios);

    // sensor
    if (sensorInfo.sensorMode == NORMAL) {
      if (continueIfSetFormartFailed(0, sensor, format))
        return status;
    }
  }

  if (bypassSet == false) {
    // seninf
    if (continueIfSetFormartFailed(0, seninf, format))
      return status;
  }

  // update format for meta channels
  setMetaSize(channelId, sensorInfo, format);

  if (continueIfSetFormartFailed(channelId, seninf, format))
    return status;

  return status;
}

/**
 * Config isp pipeline
 *
 * @param[in] format: subdev format from sensor
 * @param[in] pipeline: pipeline deployment with configuration param
 * @param[in] requestFd: to align with specific frame request
 * @param[in] m2m: whether is m2m or not
 * @param[out] configureStatus: CamsysDeployment config result feedback code
 * @return status code
 */
int32_t PipeMgr::configPipeline(struct v4l2_subdev_format& format,
                                std::shared_ptr<PipelineDeployment> pipeline,
                                int32_t requestFd,
                                bool m2m,
                                PipelineDeployStatus& configureStatus) {
  CAM_TRACE_CALL();

  int32_t status = NSCam::toLiteral(EPipeMgr::NO_ERROR);
  struct mtk_cam_resource camsysResource;
  int64_t worstCaseFeatureId = EFeatureId::NORMAL_FEATURE;
  int64_t realCaseFeatureId  = EFeatureId::NORMAL_FEATURE;

  if (pipeline->getStreamInfo().size() <= 0)
    return status;

  const uint32_t pipelineSchema = pipeline->getPipelineSchema();
  const auto sensorId = isp7::SensorId(pipeline->getSensorId());
  auto sensorPipe = getSensorPipe(sensorId, pipelineSchema);
  const auto sensor = sensorPipe->getSensor();
  const auto seninf = sensorPipe->getSensorInterface();
  const EngineType engineType = pipeline->getEngineType();
  const ChannelId channelId = pipeline->getChannelId();
  const ResourceStrategy resourceStrategy = pipeline->getResourceStrategy();
  auto pdeInfo = pipeline->getPDEUsage();
  bool bypassSet =
      (channelId >= CHANNEL_ID_PDAF_START && channelId < CHANNEL_ID_PDAF_END)
          ? true
          : false;
  // choose a spare PipeStream that has a Camsys pipeline set internally.
  // if a spare PipeStream exists, pairs it with the respective SensorPipe
  // that maps to a sensor-to-seninf pair, accordingly.

  // bind a pipestream for the one willing to use
  auto pipeStream =
    bind(isp7::SensorId(sensorId), pipelineSchema, channelId, engineType);
  if (!pipeStream) {
    LOGE("bind SensorPipe(%d) to PipeStream failed", sensorId);
    configureStatus.insert(std::make_pair(sensorId, status));
    return status;
  }

  // NOTE: force request fd to -1 if not streaming on
  const auto engine = pipeStream->getEngine();
  if (!pipeStream->isActive()) {
    LOGW("pipeStream(%s) is not active, force request fd to -1",
      engine->getName());
    requestFd = -1;
  }

  // set bound PipeStream to SensorPipe
  sensorPipe->setBoundPipeStream(channelId, pipeStream);
  if (pipeStream->isSwitching() && channelId == CHANNEL_ID_IMG0) {
    auto listener =
      std::make_unique<SensorPipe::EventAvailableListenerImpl>(
      *(sensorPipe.get()));
    pipeStream->appendEventAvailableListener(std::move(listener));

    // if sensorPipe is not in active status but pipeStream is switching.
    // It is the case that sensorPipe launch first time, and try to seize
    // pipeStream on first frame
    // we set flag to tell sensorPipe to bypass checking when start
    {
      std::lock_guard<std::mutex> _l(sensorPipe->stateLock_);
      if (sensorPipe->state_ != SensorPipe::State::STREAM_ON &&
          sensorPipe->state_ != SensorPipe::State::STREAM_ON_WITH_FRAME) {
        sensorPipe->isFirstLaunchAndSwitching_ = true;
        LOGD("engine(%s) is already ACTIVE while sensorId(%u) "
          "is in the first launch", engine->getName(), sensorId);
      }
    }
  }

  // generate Camsys topology set
  const CamsysTopology camsysTopology =
      buildCamsysTopology(*sensorPipe, *pipeStream, channelId);

  auto isLinkError = [&](int32_t status, const char* logPrefix,
                         const auto& source, const auto& sink) {
    if (status < 0) {
      LOGE("%s link %*s->%*s failed", logPrefix,
           static_cast<int>(source.length()), source.data(),
           static_cast<int>(sink.length()), sink.data());
      configureStatus.insert(std::make_pair(sensorId, status));
      return true;
    }

    LOGD("%s link %*s->%*s", logPrefix, source.length(), source.data(),
         sink.length(), sink.data());

    return false;
  };

  // sensor -> seninf
  auto& sensorInfo = pipeline->getSensorInfo();
  if (sensorInfo.sensorMode == NORMAL && bypassSet == false) {
    status = mtkV4l2Cam_->setupLink(mediaIdx_, camsysTopology.sensor,
                                    camsysTopology.seninf, camsysTopology,
                                    requestFd);
    if (isLinkError(status, "setup", camsysTopology.sensor,
                    camsysTopology.seninf))
      return status;
  }
  // seninf -> engine link only happens camsys is configurable
  DLOGD("setup link seninf->%s",
        engineType == EngineType::RAW
            ? "raw"
            : engineType == EngineType::CAMSV ? "camsv" : "mraw");
  const auto& engine__(engineType == EngineType::RAW
                           ? camsysTopology.rawTopology.engine
                           : camsysTopology.camsvTopology.engine);
  if (engineType == EngineType::RAW) {
    status = mtkV4l2Cam_->setupLink(mediaIdx_, camsysTopology.seninf, engine__,
                                    camsysTopology, requestFd);
  } else if (engineType == EngineType::CAMSV) {
    status = mtkV4l2Cam_->setupLink(mediaIdx_, camsysTopology.seninf, engine__,
                                    camsysTopology, requestFd);
  } else if (engineType == EngineType::MRAW) {
    status = mtkV4l2Cam_->setupLink(mediaIdx_, camsysTopology.seninf, engine__,
                                    camsysTopology, requestFd);
  } else {
    CAM_ULOGM_ASSERT(0, "unsupported engineType(%s)",
                     StringProvider::toString(engineType).c_str());
  }

  // get sensor's static information
  // NOTE: CAMSYS driver need to configure the hardware in
  // the worst-case configuration before streaming on.
  auto[ scenarioId, fps, vblank, hblank,
        pixelRate, custPixelRate, grabWindowWidth, grabWindowHeight ] =
      sensorPipe->getSensorStaticInformation(
        sensorInfo.worstSensorScenario != SENSOR_SCENARIO_ID_NONE ?
        sensorInfo.worstSensorScenario :
        sensorInfo.sensorScenario,
        status);
  if (UNLIKELY(status != NSCam::toLiteral(EPipeMgr::NO_ERROR))) {
    LOGE("get sensor static information failed(%d)", status);
    configureStatus.insert(std::make_pair(sensorId, status));
    return status;
  }

  // get and set sensor hblank/vblank/fps
  SensorControl control;
  if (sensorInfo.sensorMode == NORMAL && engineType == EngineType::RAW) {
    if (sensorInfo.fps > 0) {
      status = setFrameInterval(sensor, format, sensorInfo.fps, true);
      if (status != NSCam::toLiteral(EPipeMgr::NO_ERROR)) {
        configureStatus.insert(std::make_pair(sensorId, status));
        return status;
      }
    }

    struct v4l2_subdev_frame_interval frameInterval;
    v4l2_frame_interval_which(frameInterval) = V4L2_SUBDEV_FORMAT_ACTIVE;
    status = getFrameIntervals(sensor, frameInterval);
    if (status != NSCam::toLiteral(EPipeMgr::NO_ERROR)) {
      LOGE("getFrameIntervals(%d) failed", status);
      configureStatus.insert(std::make_pair(sensorId, status));
      return status;
    }

    // initialize sensor resource configuration
    auto& sensorResource(camsysResource.sensor_res);
    sensorResource.interval = frameInterval.interval;
    sensorResource.hblank = hblank;
    sensorResource.vblank = vblank;
    sensorResource.pixel_rate = pixelRate;
    sensorResource.cust_pixel_rate = custPixelRate;
  }

  // set format (engine)
  // NOTE: format negotiation happens here
  format.pad = 0;
  status = setFormat(engine, format);
  if (status != NSCam::toLiteral(EPipeMgr::NO_ERROR)) {
    LOGE("set format to engine(%s) failed, please check resource plan",
         engine->getName());
    configureStatus.insert(std::make_pair(sensorId, status));
    return status;
  }

  const auto[ rawMinNum, rawMaxNum ] = pipeline->getRawNum();
  const int binSwitch = pipeline->getBinSwitch();
  const PixelMode pixelMode = pipeline->getPixelMode();
  if (engineType == EngineType::RAW) {
    batchBufferAmount_[sensorId][channelId] = sensorInfo.batchNum;
    auto& exposureCapableAmount(sensorCapableExposureNum_[sensorId]);

    if (sensorInfo.sensorMode == STAGGER_TEST_PATTERN) {
      // FIXME(MTK): stagger test pattern flow is outdated
      uint32_t exposureAmount = 1;
      realCaseFeatureId = (exposureAmount == 2)
                                 ? EFeatureId::STAGGER_2_EXPOSURE_LE_SE
                                 : EFeatureId::STAGGER_3_EXPOSURE_LE_ME_SE;
    } else if (sensorInfo.sensorMode == EXT_ISP_TEST_PATTERN) {
      realCaseFeatureId = EFeatureId::EXT_ISP_CUS_1;
    } else if (sensorInfo.sensorMode == RAW_AND_W_TEST_PATTERN) {
      realCaseFeatureId = EFeatureId::WITH_W_CHANNEL;
    } else {
      FeatureResult result;
      decideFeature(realCaseFeatureId, sensorInfo.sensorScenario,
                    sensorPipe, sensorInfo, m2m, result);
      realCaseFeatureId = std::get<1>(result);

      // get worst-case sensor scenario if exists
      if (sensorInfo.worstSensorScenario != SENSOR_SCENARIO_ID_NONE) {
        decideFeature(worstCaseFeatureId, sensorInfo.worstSensorScenario,
                      sensorPipe, sensorInfo, m2m, result);
        worstCaseFeatureId = std::get<1>(result);

        // NOTE: By worst scenario during config stage,
        // PipeMgr remembers the maximum capable exposure of the sensor.
        // Stagger is 2-exp or 3-exp while m-stream is 1-exp.
        // This can clearly separate the stagger case from the m-stream case.
        exposureCapableAmount =
          std::get<2>(result) > 0 ? std::get<2>(result) : 1;
      }

      // not raw switch, update pipestream feature right away
      if (pipeStream->getEngineType() == EngineType::RAW) {
        if (!pipeStream->isSwitching()) {
            if (pipeStream->isIdle()) {
              // before stream on
              SensorControl control {
                .id = V4L2_CID_MTK_CAM_FEATURE,
                .value = realCaseFeatureId,
                .request_fd = requestFd,
              };

              status = setControl(pipeStream->getEngine(), control,
                                  false, false, true);
              if (status != NSCam::toLiteral(EPipeMgr::NO_ERROR)) {
                LOGE("setControl(%s) failed",
                    StringProvider::toString(control.id).c_str());
                configureStatus.insert(std::make_pair(sensorId, status));
                return status;
              }

              pipemgr_->pipeStreamFeatureId_[pipeStream->getEngineId()] =
                  realCaseFeatureId;
            } else if (pipeStream->isActive()) {
              // per-frame control
              pipemgr_->pipeStreamFeatureId_[pipeStream->getEngineId()] =
                  realCaseFeatureId;
              pipeStream->featureChangeRequest(requestFd);
              LOGD("raw feature will change on requestFd(%d)", requestFd);
            }
        } else if (pipeStream->isSwitching()) {
            pipemgr_->pipeStreamFeatureId_[pipeStream->getEngineId()] =
                realCaseFeatureId;
            pipeStream->featureChangeRequest(requestFd);
            LOGD("raw feature will change on requestFd(%d)", requestFd);
        }
      }

      LOGD("worstCaseFeature(0x%x) realCaseFeature(0x%x)",
        worstCaseFeatureId, realCaseFeatureId);
    }

    featureId_[sensorId] = realCaseFeatureId;

    const auto& sensorResource(camsysResource.sensor_res);
    auto& rawResource(camsysResource.raw_res);

    // to avoid modifiy the seninf's source pad format, which is used for
    // format negotiation,
    // create a copy of seninf's source pad format, modify its width and height
    // with sensor scenario's grab window width and height,
    // and then pass it to engine's sink pad format it bound to
    auto formatForResourceCalculation   = format.format;
    formatForResourceCalculation.width  = grabWindowWidth;
    formatForResourceCalculation.height = grabWindowHeight;
    camsysResource.sink_fmt = &formatForResourceCalculation;

    // initialize hardware engine resource configuration
    rawResource.feature = getFeatureId(
      sensorInfo.worstSensorScenario != SENSOR_SCENARIO_ID_NONE ?
      worstCaseFeatureId : realCaseFeatureId, pipelineSchema);
    rawResource.strategy = resourceStrategy;
    rawResource.raw_max = rawMaxNum == 0 ? MTK_CAM_RESOURCE_DEFAULT : rawMaxNum;
    rawResource.raw_min = rawMinNum == 0 ? MTK_CAM_RESOURCE_DEFAULT : rawMinNum;
    rawResource.bin = binSwitch;
    rawResource.path_sel = MTK_CAM_RESOURCE_DEFAULT;
    rawResource.pixel_mode = pixelMode;
    rawResource.hw_mode = sensorInfo.hwMode;
    rawResource.img_wbuf_size     = MTK_CAM_RESOURCE_DEFAULT;

    printResource(PipeMgr::CONFIGURE, PipeMgr::USER_SETTING,
                  sensorInfo.sensorScenario,
                  sensorInfo.worstSensorScenario, camsysResource);

    struct v4l2_ext_control ext_ctrl {
      .id = V4L2_CID_MTK_CAM_RAW_RESOURCE_CALC, .size = sizeof(camsysResource),
      .ptr = &camsysResource
    };

    DLOGD("[BEFORE RAW_RESOURCE] wxh(%ux%u, 0x%08x) pad(%u) colorspace(%d)",
          format.format.width, format.format.height, format.format.code,
          format.pad, format.format.colorspace);

    {
      CAM_TRACE_NAME("rawResourceCalc");
      status = setControl(pipeStream->getEngine(), &ext_ctrl, requestFd);
      if (status != NSCam::toLiteral(EPipeMgr::NO_ERROR)) {
        LOGE("setControl(%s) failed",
             StringProvider::toString(ext_ctrl.id).c_str());
        configureStatus.insert(std::make_pair(sensorId, status));
        return status;
      }
    }

    DLOGD("[AFTER RAW_RESOURCE] wxh(%ux%u, 0x%08x) pad(%u) colorspace(%d)",
          format.format.width, format.format.height, format.format.code,
          format.pad, format.format.colorspace);

    printResource(PipeMgr::CONFIGURE, PipeMgr::DRIVER_REPORT,
                  sensorInfo.sensorScenario,
                  sensorInfo.worstSensorScenario, camsysResource);
  }

  // close switching status, since it is no longer needed in rest of the part
  if (pipeStream->isSwitching()) {
    pipeStream->switching(false);
    LOGD("engine(%s) set switching status back to false", engine->getName());
  }

  // HSF Control
  if (engineType == EngineType::RAW) {
    control.id = V4L2_CID_MTK_CAM_HSF_EN;
    control.value = sensorInfo.hsf_en;
    status = setControl(pipeStream->getEngine(), control, false, true, true);
    if (status != NSCam::toLiteral(EPipeMgr::NO_ERROR)) {
      LOGE("set V4L2_CID_MTK_CAM_HSF_EN:%" PRId64 " failed", control.value);
      configureStatus.insert(std::make_pair(sensorId, status));
      return status;
    }
  }

  auto isPDEenabled = [&]() {
    if (pdeInfo.supported && engineType == EngineType::RAW &&
        max_pdo_size_ && max_pdi_size_)
      return true;
    return false;
  };

  // PDE: set the pde sensor max size to the kernel
  if (engineType == EngineType::RAW)
    configPDEInformation(pipeStream->getEngine(), pdeInfo);

  // update core input size
  NSCam::MSize coreInputSize;
  if (bypassSet == false) {
    if (binSwitch == BIN_ON || binSwitch == CBN_2X2_ON) {
      coreInputSize.w = format.format.width >> 1;
      coreInputSize.h = format.format.height >> 1;
    } else if (binSwitch == CBN_3X3_ON) {
      coreInputSize.w = format.format.width / 3 & ~1;
      coreInputSize.h = format.format.height / 3 & ~1;
    } else if (binSwitch == CBN_4X4_ON) {
      coreInputSize.w = format.format.width >> 2;
      coreInputSize.h = format.format.height >> 2;
    } else {
      coreInputSize.w = format.format.width;
      coreInputSize.h = format.format.height;
    }
    coreInputSizePool_[sensorId] = coreInputSize;
  }
  LOGD("update core input size: pool size(%zu)", coreInputSizePool_.size());

  // stream outputs
  int buf_state = 0;
  int nodeCount = 0;
  for (const auto& info : pipeline->getStreamInfo()) {
    auto bufferPool = pipeStream->getBufferPool(info.nodeId);

    CAM_ULOGM_ASSERT(bufferPool,
                     "[%s] invalid buffer pool of node(%s), please check it",
                     pipeStream->getEngine()->getName(),
                     StringProvider::toString(info.nodeId).c_str());

    // create stream info
    bufferPool->streamInfo = std::move(std::make_shared<StreamInfo>(info));

    LOGD("configure node(%s)", StringProvider::toString(info.nodeId).c_str());

    // raw topology
    const auto& rawTopology(camsysTopology.rawTopology);

    switch (info.nodeId) {
      // images
      case NODE_ID_MAIN_STREAM:
      case NODE_ID_SVIMGO_1:
      case NODE_ID_SVIMGO_2:
      case NODE_ID_RAWI_2:
      case NODE_ID_YUVO_1:
      case NODE_ID_YUVO_2:
      case NODE_ID_YUVO_3:
      case NODE_ID_YUVO_4:
      case NODE_ID_YUVO_5:
      case NODE_ID_DRZS4NO_1:
      case NODE_ID_DRZS4NO_2:
      case NODE_ID_DRZS4NO_3:
      case NODE_ID_RZH1N2TO_1:
      case NODE_ID_RZH1N2TO_2:
      case NODE_ID_RZH1N2TO_3: {
        nodeCount++;
        V4L2Format streamFormat;

        // raw engine's source pad
        format.pad = getRawPad(info.nodeId);
        format.which = V4L2_SUBDEV_FORMAT_ACTIVE;
        format.format.width = info.size.w;
        format.format.height = info.size.h;
        format.format.field = V4L2_FIELD_NONE;

        auto streamEntity = pipeStream->getStream(info.nodeId);

        status = setFormat(engine, format);
        if (status != NSCam::toLiteral(EPipeMgr::NO_ERROR)) {
          configureStatus.insert(std::make_pair(sensorId, status));
          return status;
        }

        // sink pad (input of node)
        // query capability
        // queryCapability(streamEntity);
        // query format
        // queryFormat(info.nodeId);

        // config format
        streamFormat.SetType(getBufType(streamEntity));
        streamFormat.SetWidth(format.format.width);
        streamFormat.SetHeight(format.format.height);
        streamFormat.SetBytesPerLine(info.stride, 0);
        streamFormat.SetSizeImage(format.format.width * format.format.height,
                                  0);
        streamFormat.SetRequestFd(requestFd);

        uint32_t pixelFormat = getPixelFormat(info.imageFormat);

        if (pixelFormat != eImgFmt_UNKNOWN)
          streamFormat.SetPixelFormat(pixelFormat);

        status = setFormat(streamEntity, streamFormat);
        if (status != NSCam::toLiteral(EPipeMgr::NO_ERROR)) {
          LOGE("[%s] set format failed",
               StringProvider::toString(info.nodeId).c_str());
          configureStatus.insert(std::make_pair(sensorId, status));
          return status;
        }
        // setup buffer
        if (info.pool.bufNum > 0) {
          // keep size image for buffer dump
          (*bufferPool.get()).streamInfo->sizeImage = streamFormat.SizeImage(0);
        }
        break;
      }
      // statistics
      case NODE_ID_META_STATS_CFG:
      case NODE_ID_EXTMETA_STATS_0:
      case NODE_ID_EXTMETA_STATS_1:
      case NODE_ID_EXTMETA_STATS_2:
      case NODE_ID_META_STATS_0:
      case NODE_ID_META_STATS_1:
      case NODE_ID_META_STATS_2: {
        nodeCount++;
        if (info.pool.bufNum > 0) {
          if (mIsBufferDumpEnable && mIsDumpFolderExist) {
            std::shared_ptr<MetaFormat> metaCfgFmt =
                queryMetaFormat(info.nodeId);
            (*bufferPool.get()).streamInfo->sizeImage = metaCfgFmt->buffersize;
            // PDE: require both meta_cfg/meta_out0
            buf_state |= 1 << info.nodeId;
          }
        }
        if (info.nodeId == NODE_ID_EXTMETA_STATS_0)
            std::shared_ptr<MetaFormat> metaCfgFmt =
                queryMetaFormat(info.nodeId);
        break;
      }
      // image
      case NODE_ID_SV_MAIN_STREAM: {
        nodeCount++;
        V4L2Format streamFormat;

        auto streamEntity = pipeStream->getStream(info.nodeId);

        format.pad = 1;
        format.which = V4L2_SUBDEV_FORMAT_ACTIVE;
        format.format.width = info.size.w;
        format.format.height = info.size.h;
        format.format.code =
            getSensorMbusCode(sensorInfo.sensorScenario, sensorId);
        format.format.field = V4L2_FIELD_NONE;
        status = setFormat(pipeStream->getEngine(), format);
        if (status != NSCam::toLiteral(EPipeMgr::NO_ERROR)) {
          configureStatus.insert(std::make_pair(sensorId, status));
          return status;
        }

        streamFormat.SetType(getBufType(streamEntity));
        streamFormat.SetWidth(info.size.w);
        streamFormat.SetHeight(info.size.h);
        streamFormat.SetBytesPerLine(info.stride, 0);
        streamFormat.SetSizeImage(info.size.w * info.size.h, 0);
        streamFormat.SetRequestFd(requestFd);

        uint32_t pixelFormat = getPixelFormat(info.imageFormat);

        if (pixelFormat != eImgFmt_UNKNOWN)
          streamFormat.SetPixelFormat(pixelFormat);

        status = setFormat(streamEntity, streamFormat);
        if (status != NSCam::toLiteral(EPipeMgr::NO_ERROR)) {
          LOGE("[%s] set format failed",
               StringProvider::toString(info.nodeId).c_str());
          configureStatus.insert(std::make_pair(sensorId, status));
          return status;
        }

        // setup buffer
        if (info.pool.bufNum > 0) {
          // keep size image for buffer dump
          (*bufferPool.get()).streamInfo->sizeImage = streamFormat.SizeImage(0);
        }
        break;
      }
      case NODE_ID_MRAW_META_STATS_CFG:
      case NODE_ID_MRAW_META_STATS_0: {
        nodeCount++;
        if (info.pool.bufNum > 0) {
          if (mIsBufferDumpEnable && mIsDumpFolderExist) {
            std::shared_ptr<MetaFormat> metaCfgFmt =
                queryMetaFormat(info.nodeId);
            (*bufferPool.get()).streamInfo->sizeImage = metaCfgFmt->buffersize;
            buf_state |= 1 << info.nodeId;
          }
        }
        break;
      }
      default: {
        LOGD("Node(%s) is not supported",
             StringProvider::toString(info.nodeId).c_str());
        break;
      }
    }
  }

  // PDE: check while the pdeUsage ready only
  if (isPDEenabled())
    getPDEInformation(pipeStream->getEngine(), pdeInfo, buf_state);


  if (nodeCount == 0)
    LOGW("no stream node config for sensor:%d", sensorId);

  return status;
}

/**
 * @brief resource strategy try control
 * @param[in]: engine entity
 * @param[in]: engine type
 * @param[in]: control table
 */
EPipeMgr PipeMgr::tryResource(SharedMediaEntity engine,
                              EngineType engineType,
                              TryControlTable& controls) {
  if (UNLIKELY(engineType != EngineType::RAW)) {
    LOGW("only RAW engine supports resource calculation, do nothing");
    return EPipeMgr::NO_OPERATION;
  }

  EPipeMgr status = EPipeMgr::NO_ERROR;

  for (auto& [cid, value, isDefault] : controls) {
    // try control
    status = EPipeMgr(tryControl(engine, cid, value, isDefault));
    if (status != EPipeMgr::NO_ERROR) {
      LOGE("resource configuration(%u) value(%llu) failed", cid, value);
      break;
    }
  }

  return status;
}

/**
 * @brief resource strategy configuration control
 * @param[in]: engine entity
 * @param[in]: engine type
 * @param[in]: control table
 */
EPipeMgr PipeMgr::configureResource(SharedMediaEntity engine,
                                    EngineType engineType,
                                    const ConfigureControlTable& controls) {
  if (UNLIKELY(engineType != EngineType::RAW)) {
    LOGW("only RAW engine supports resource calculation, do nothing");
    return EPipeMgr::NO_OPERATION;
  }

  EPipeMgr status = EPipeMgr::NO_ERROR;
  SensorControl control;

  for (const auto& [cid, value, isDefault, immediate] : controls) {
    // set control
    control.id = cid;
    control.value = value;
    status = EPipeMgr(setControl(engine, control, isDefault, immediate, true));
    if (status != EPipeMgr::NO_ERROR) {
      LOGE("resource configuration(%u) value(%llu) failed", cid, value);
      break;
    }
  }

  if (status != EPipeMgr::NO_ERROR)
    return status;

  if (mIsAfDumpEnable) {
    status = setRawPath(engine, MainStreamPathControl(1));
    if (status != EPipeMgr::NO_ERROR)
      return status;
  }

  return status;
}

/**
 * Stream on all dma nodes for specific pipestream.
 *
 * @param[in]: pipeStream to stream on
 * @return status code
 */
int32_t PipeMgr::streamOn(std::shared_ptr<PipeStream> pipeStream) {
  int32_t status = NSCam::toLiteral(EPipeMgr::NO_ERROR);
  std::string stramonnodes = "node: ";

  auto pipielineSet = pipeStream->getPipelineSet();
  const std::string_view engineName(pipeStream->getEngine()->getName());
  for (auto item : pipielineSet) {
    const std::string_view entityName(item.second->getName());
    // since subdevice has no video buffer
    if (engineName == entityName)
      continue;

    std::shared_ptr<V4L2VideoNode> videoNode;
    struct media_entity_desc entityDesc;
    auto stream = item.second;

    stream->getDevice((std::shared_ptr<V4L2Device>&)videoNode);
    stream->getEntityDesc(entityDesc);

    stramonnodes = stramonnodes + "|" + videoNode->Name();
    stramonnodes = stramonnodes + "[" + entityDesc.name + "]";

    std::string::size_type i = stramonnodes.find("/dev/video");
    if (LIKELY(i != std::string::npos))
      stramonnodes.erase(i, 10);

    auto nodeId = pipeStream->toNodeId(item.first);
    auto bufferPool = pipeStream->getBufferPool(nodeId);
    if (!bufferPool) {
      LOGE("get BufferPool failed with node(%s)",
           StringProvider::toString(nodeId).c_str());
      return -1;
    }

    if (!pipeStream->isBufSetup()) {
      status = setupBuffer(
        *videoNode, entityDesc, V4L2_MEMORY_DMABUF, *bufferPool.get());
      if (status != NSCam::toLiteral(EPipeMgr::NO_ERROR)) {
        return status;
      }
    }

    status = streamOn(*videoNode, entityDesc);
    if (status != NSCam::toLiteral(EPipeMgr::NO_ERROR))
      return status;

    if (pipeStream->isIdle()) {
      // add video node's file descriptor to the PipeStream instance
      // it belongs to
      status = NSCam::toLiteral(pipeStream->addVideoNode(
          nodeId, std::move(videoNode)));
      if (status != NSCam::toLiteral(EPipeMgr::NO_ERROR))
        return status;
    }
  }

  pipeStream->dumpAllVideoNodes();

  LOGD("%s requestBuf(%d)",
       stramonnodes.c_str(), !pipeStream->isBufSetup());
  pipeStream->updateBufSetupStatus(true);

  return status;
}

/**
 * Start streaming of a pipeline
 *
 * @param[in] sensorId: the pipeline sensor id to start streaming
 * @return status code
 */
int32_t PipeMgr::start(uint32_t sensorId, ChannelId channelId) {
  CAM_TRACE_NAME("PipeMgr.start");

  std::lock_guard<std::mutex> _l(lock_);

  std::shared_ptr<IPipelineDeployment> pipeline =
      getPipeline(sensorId, channelId);
  if (!pipeline) {
    LOGE("%s pipeline %d with channlId %d doesn't exist", __FUNCTION__,
         sensorId, channelId);
    return NSCam::toLiteral(EPipeMgr::ERROR);
  }

  auto pipeStream = find(isp7::SensorId(sensorId), channelId);
  if (!pipeStream) {
    LOGE("cannot find PipeStream with sensorId(%u) channelId(%d)", sensorId,
         channelId);
    return NSCam::toLiteral(EPipeMgr::ERROR);
  }

  auto sensorPipe = sensorPipes_.at(pipemgr::isp7::SensorId(sensorId));

  int32_t status = NSCam::toLiteral(EPipeMgr::NO_ERROR);

  auto engine = pipeStream->getEngine();
  if (pipeStream->isActive()) {
    // return anyway if is ACTIVE
    if (sensorPipe->isFirstLaunchAndSwitching_) {
      LOGW("engine(%s) is already ACTIVE while sensorId(%u) "
        "is in the first launch", engine->getName(), sensorId);
      return NSCam::toLiteral(EPipeMgr::NO_ERROR);
    } else {
      LOGE("engine(%s) with sensorId(%u) is already ACTIVE",
        engine->getName(), sensorId);
      return NSCam::toLiteral(EPipeMgr::ERROR);
    }
  } else if (pipeStream->isSuspend()) {
    LOGW("engine(%s) with sensorId(%u) is SUSPEND",
        engine->getName(), sensorId);

    if (pipeStream->getEngineType() == EngineType::RAW) {
        const auto id = isp7::SensorId(sensorId);
        SensorControl control;

        control.id = V4L2_CID_MTK_CAM_FEATURE;
        control.value = featureId_[id];

        status = setControl(pipeStream->getEngine(), control,
            false, true, true);
        if (status != NSCam::toLiteral(EPipeMgr::NO_ERROR))
          return status;
    }
  } else if (pipeStream->isFeatureChanging(-1)) {
    // start from idle and pipestream feature change
    if (pipeStream->getEngineType() == EngineType::RAW) {
      SensorControl control;
      int64_t featureId = pipeStreamFeatureId_[pipeStream->getEngineId()];

      control.id = V4L2_CID_MTK_CAM_FEATURE;
      control.value = featureId;

      status = setControl(pipeStream->getEngine(), control,
          false, true, true);
      if (status != NSCam::toLiteral(EPipeMgr::NO_ERROR))
        return status;
      LOGD("engine(%s) with sensorId(%u) is switched to "
        "V4L2_CID_MTK_CAM_FEATURE(0x%x)",
        engine->getName(), sensorId, featureId);
      pipeStream->featureChanging(false);
    }
  }

  // subscribe events and start event thread
  LOGD("sensorId(%u) engine(%s) register event %s",
    sensorId, engine->getName(),
    channelId == CHANNEL_ID_IMG0 ? "and start event thread" : "");

  std::shared_ptr<V4L2Device> subDevice;
  struct media_entity_desc entityDesc;
  engine->getDevice((std::shared_ptr<V4L2Device>&)subDevice);
  engine->getEntityDesc(entityDesc);
  CAM_ULOGM_ASSERT(engine, "get engine(%s) failed", engine->getName());

  subscribeEvent(*subDevice, entityDesc, V4L2_EVENT_EOS);
  subscribeEvent(*subDevice, entityDesc, V4L2_EVENT_FRAME_SYNC);
  subscribeEvent(*subDevice, entityDesc, V4L2_EVENT_REQUEST_DRAINED);
  if (pipeline->getEngineType() == EngineType::RAW) {
    subscribeEvent(*subDevice, entityDesc, V4L2_EVENT_REQUEST_DUMPED);
    subscribeEvent(*subDevice, entityDesc, V4L2_EVENT_ESD_RECOVERY);

    // external ISP event
    if ((pipeline->getPipelineSchema() & PipelineSchema::EXTERNAL_ISP)
        == PipelineSchema::EXTERNAL_ISP) {
      subscribeEvent(*subDevice, entityDesc, V4L2_EVENT_REQUEST_SENSOR_TRIGGER);
      subscribeEvent(*subDevice, entityDesc, V4L2_EVENT_EXTISP_CAMSYS_READY);
    }
  }

  std::string stramonnodes = "node: ";

  // start all nodes
  streamOn(pipeStream);

  // start event thread
  if (channelId == CHANNEL_ID_IMG0)
    pipeStream->startEventLoop();

  pipeStream->transitState(PipeStream::State::ACTIVE);

  return status;
}

/**
 * Stream off all dma nodes for specific pipestream.
 *
 * @param[in]: pipeStream to stream off
 * @release[in]: release buffer or not
 * @return status code
 */
int32_t PipeMgr::streamOff(std::shared_ptr<PipeStream> pipeStream,
                           bool release) {
  DLOGD("%s +", __FUNCTION__);

  CAM_TRACE_NAME("PipeMgr.streamOff");

  int32_t status = NSCam::toLiteral(EPipeMgr::NO_ERROR);
  auto pipielineSet = pipeStream->getPipelineSet();
  const std::string_view engineName(pipeStream->getEngine()->getName());
  std::string stramonnodes = "node: ";

  for (auto item : pipielineSet) {
    const std::string_view entityName(item.second->getName());
    // since subdevice has no video buffer
    if (engineName == entityName)
      continue;

    std::shared_ptr<V4L2VideoNode> videoNode;
    struct media_entity_desc entityDesc;
    auto stream = item.second;

    stream->getDevice((std::shared_ptr<V4L2Device>&)videoNode);
    stream->getEntityDesc(entityDesc);

    stramonnodes = stramonnodes + "|" + videoNode->Name();
    stramonnodes = stramonnodes + "[" + entityDesc.name + "]";

    std::string::size_type i = stramonnodes.find("/dev/video");
    if (LIKELY(i != std::string::npos))
      stramonnodes.erase(i, 10);

    status = streamOff(*videoNode, entityDesc);
    if (status != NSCam::toLiteral(EPipeMgr::NO_ERROR))
      return status;

    // NOTE: release buffer for non-suspend use case
    if (release) {
      status = releaseBuffer(*videoNode, entityDesc, V4L2_MEMORY_DMABUF);
      if (status != NSCam::toLiteral(EPipeMgr::NO_ERROR))
        return status;
    }
  }

  if (release) {
    // clear all video nodes after streaming off
    pipeStream->clearAllVideoNodes();
  }

  LOGD("%s releasebuffer(%d)", stramonnodes.c_str(), release);
  DLOGD("%s -", __FUNCTION__);
  pipeStream->updateBufSetupStatus(!release);

  return status;
}

/**
 * Stop streaming of a pipeline
 *
 * @param[in] sensorId: the pipeline sensor id
 * @return status code
 */
int32_t PipeMgr::stop(uint32_t sensorId,
                      ChannelId channelId,
                      StopPhase phase,
                      StopOption opt) {
  CAM_TRACE_NAME("PipeMgr.stop");

  DLOGD("%s +", __FUNCTION__);

  std::lock_guard<std::mutex> _l(lock_);

  std::shared_ptr<IPipelineDeployment> pipeline =
      getPipeline(sensorId, channelId);
  if (!pipeline) {
    LOGE("%s pipeline %d with channelId %d doesn't exist", __FUNCTION__,
         sensorId, channelId);
    return NSCam::toLiteral(EPipeMgr::ERROR);
  }

  auto pipeStream = find(isp7::SensorId(sensorId), channelId);
  if (!pipeStream) {
    LOGE("cannot find PipeStream with sensorId(%u) channelId(%d)", sensorId,
         channelId);
    return NSCam::toLiteral(EPipeMgr::ERROR);
  }

  if (!pipeStream->isActive()) {
    LOGW("PipeStream with sensorId(%u) is already IDLE", sensorId);
    // We shound not return here, else sensorPipes operated by the follow flows
    // will not release the buffers.
    // 1. stop(release=false) 2. stop(release=true)
  }

  int32_t status = NSCam::toLiteral(EPipeMgr::NO_ERROR);

  if (phase == SP_STREAM_OFF) {
    // SP_STREAM_OFF stage, release indicates release/detach buffer.
    bool release = (opt == StopOption::KEEP_LINK_ONLY) ||
                   (opt == StopOption::RELEASE_ALL);
    streamOff(pipeStream, release);

    // stop event thread
    if (channelId == CHANNEL_ID_IMG0)
      pipeStream->stopEventLoop();
  }

  // NOTE: unbind PipeStream for non-suspend use case
  if (phase == SP_UNBIND) {
    if (opt == StopOption::RELEASE_ALL) {
      pipeStream->transitState(PipeStream::State::IDLE);
      if (isMstream(sensorId)) {
        const auto id = isp7::SensorId(sensorId);

        featureId_[id] = EFeatureId::NORMAL_FEATURE;
        pipeStreamFeatureId_[pipeStream->getEngineId()] =
            EFeatureId::NORMAL_FEATURE;
      }
      if (!unbind(isp7::SensorId(sensorId),
                  pipeline->getChannelId(),
                  pipeline->getEngineType()))
        return NSCam::toLiteral(EPipeMgr::ERROR);
    } else {
      pipeStream->transitState(PipeStream::State::SUSPEND);
    }
  }

  DLOGD("%s -", __FUNCTION__);

  return status;
}

/**
 * Start streaming of a raw pipe
 *
 * @param[in] rawPipeId: the pipeline raw pipe id to start streaming
 * @return status code
 */
int32_t PipeMgr::startRawPipe(uint32_t rawPipeId) {
  std::lock_guard<std::mutex> _l(lock_);
  std::shared_ptr<IPipelineDeployment> pipeline = getPipeline(rawPipeId);
  if (!pipeline) {
    LOGE("%s pipeline with mid %d doesn't exist", __FUNCTION__, rawPipeId);
    return NSCam::toLiteral(EPipeMgr::ERROR);
  }

  auto pipeStream = find(rawPipeId);
  if (!pipeStream) {
    LOGE("cannot find PipeStream with rawPipeId(%u)", rawPipeId);
    return NSCam::toLiteral(EPipeMgr::ERROR);
  }

  int32_t status = NSCam::toLiteral(EPipeMgr::NO_ERROR);
  if (pipeStream->isActive()) {
    LOGE("PipeStream with rawPipeId(%u) is already ACTIVE, switching:%d",
         rawPipeId, pipeStream->isSwitching() ? 1 : 0);
    // return anyway if is ACTIVE
    if (pipeStream->isSwitching())
      return NSCam::toLiteral(EPipeMgr::NO_ERROR);
    else
      return NSCam::toLiteral(EPipeMgr::ERROR);
  } else if (pipeStream->isSuspend()) {
    LOGW("PipeStream with rawPipeId(%u) is SUSPEND", rawPipeId);
  } else if (pipeStream->isFeatureChanging(-1)) {
    // start from idle and pipestream feature change
    if (pipeStream->getEngineType() == EngineType::RAW) {
      SensorControl control;
      int64_t featureId = pipeStreamFeatureId_[pipeStream->getEngineId()];

      control.id = V4L2_CID_MTK_CAM_FEATURE;
      control.value = featureId;

      status = setControl(pipeStream->getEngine(), control,
          false, true, true);
      if (status != NSCam::toLiteral(EPipeMgr::NO_ERROR))
        return status;
      LOGD("raw switch to V4L2_CID_MTK_CAM_FEATURE(0x%" PRIx64 ")",
           static_cast<uint64_t>(featureId));
      pipeStream->featureChanging(false);
    }
  }

  // subscribe events
  auto engine = pipeStream->getEngine();
  LOGD("rawPipeId(%u) engine(%s)", rawPipeId, engine->getName());

  std::shared_ptr<V4L2Device> subDevice;
  struct media_entity_desc entityDesc;
  engine->getDevice((std::shared_ptr<V4L2Device>&)subDevice);
  engine->getEntityDesc(entityDesc);
  CAM_ULOGM_ASSERT(engine, "get engine(%s) failed", engine->getName());

  subscribeEvent(*subDevice, entityDesc, V4L2_EVENT_FRAME_SYNC);
  subscribeEvent(*subDevice, entityDesc, V4L2_EVENT_REQUEST_DRAINED);
  subscribeEvent(*subDevice, entityDesc, V4L2_EVENT_EOS);
  if (pipeline->getEngineType() == EngineType::RAW)
    subscribeEvent(*subDevice, entityDesc, V4L2_EVENT_REQUEST_DUMPED);

  std::string stramonnodes = "node: ";

  // start all nodes
  streamOn(pipeStream);

  pipeStream->transitState(PipeStream::State::ACTIVE);
  return status;
}

/**
 * Stop streaming of a raw pipe
 *
 * @param[in] rawPipeId: the pipeline raw pipe id to stop streaming
 * @return status code
 */
int32_t PipeMgr::stopRawPipe(uint32_t rawPipeId, StopPhase phase,
                             StopOption opt) {
  std::lock_guard<std::mutex> _l(lock_);

  std::shared_ptr<IPipelineDeployment> pipeline = getPipeline(rawPipeId);
  if (!pipeline) {
    LOGE("%s pipeline with rawPipeId %d doesn't exist", __FUNCTION__,
         rawPipeId);
    return NSCam::toLiteral(EPipeMgr::ERROR);
  }

  auto pipeStream = find(rawPipeId);
  if (!pipeStream) {
    LOGE("cannot find PipeStream with rawPipeId(%u)", rawPipeId);
    return NSCam::toLiteral(EPipeMgr::ERROR);
  }

  if (!pipeStream->isActive()) {
    LOGW("PipeStream with rawPipeId(%u) is already IDLE", rawPipeId);
    return NSCam::toLiteral(EPipeMgr::ERROR);
  }

  int32_t status = NSCam::toLiteral(EPipeMgr::NO_ERROR);

  if (phase == SP_STREAM_OFF) {
    bool release = (opt == StopOption::KEEP_LINK_ONLY) ||
                   (opt == StopOption::RELEASE_ALL);
    streamOff(pipeStream, release);
  }

  // NOTE: unbind PipeStream for non-suspend use case
  if (phase == SP_UNBIND) {
    if (opt == StopOption::RELEASE_ALL) {
      pipeStream->transitState(PipeStream::State::IDLE);
      if (!unbind(rawPipeId))
        return NSCam::toLiteral(EPipeMgr::ERROR);
    } else {
      pipeStream->transitState(PipeStream::State::SUSPEND);
    }
  }
  return status;
}

/**
 * Retrieve the buffer type of a video device
 *
 * @param[in] videoDevEntity: the video device (media entity)
 * @return the buffer type
 */
enum v4l2_buf_type PipeMgr::getBufType(SharedMediaEntity videoDevEntity) {
  std::shared_ptr<V4L2VideoNode> videoNode;

  videoDevEntity->getDevice((std::shared_ptr<V4L2Device>&)videoNode);
  CAM_ULOGM_ASSERT(videoNode, "Get videoNode fail!");

  LOGV("%s buf type=%d", __FUNCTION__, videoNode->GetBufferType());
  return videoNode->GetBufferType();
}

/**
 * Convert sensor scenario to mbus code
 * Sensor scenario is encoded in mbus code bit[19:16].
 * Query all sensor supported mbus code and select with equal scenario bit.
 *
 * @param[in] sensorScenario: sensor scenario
 * @return mapped sensor mbus code
 */
int32_t PipeMgr::getSensorMbusCode(uint32_t sensorScenario, uint32_t sensorId) {
  int32_t mbusCode = -1;
  std::vector<uint32_t> mbusFormats =
    querySensorFormat(sensorId, SENSOR_RAW_PIPELINE);

  DLOGD("sensorScenario(%d)", sensorScenario);
  for (auto& mbus : mbusFormats) {
    uint32_t sceneChecker = (mbus >> 16) & 0xFF;
    if (sceneChecker == sensorScenario) {
      mbusCode = mbus;
      DLOGD("sensorScenario mbus code(0x%x)", mbusCode);
      break;
    }
  }

  return mbusCode;
}

/**
 * update format after do set/try format for sensor sub-device
 * for meta channels, meta size is used rather than sensor resolution
 */
int32_t PipeMgr::setMetaSize(const ChannelId& id,
                             const SensorInfo& info,
                             struct v4l2_subdev_format& format) {
  int32_t status = (int32_t)EPipeMgr::NO_ERROR;

  if (id >= CHANNEL_ID_PDAF_START && id < CHANNEL_ID_PDAF_END) {
    format.format.width = info.metaSize[id].w;
    format.format.height = info.metaSize[id].h;
  }

  DLOGD("wxh(%ux%u, 0x%08x) pad(%u) colorspace(%d)", format.format.width,
        format.format.height, format.format.code, format.pad,
        format.format.colorspace);

  return status;
}

void PipeMgr::decideFeature(
  int64_t featureId,
  uint32_t sensorScenario,
  std::shared_ptr<SensorPipe> sensorPipe,
  const struct SensorInfo& sensorInfo,
  bool m2m,
  FeatureResult& result,
  std::stringstream* debugMsg) {
  auto& [status, newFeatureId, staggerExpCount] = result;

  // 1. HDR
  {
    const auto staggerInfo = sensorPipe->getStaggerInfo(sensorScenario, status);
    CAM_ULOGM_ASSERT(
      LIKELY(status == NSCam::toLiteral(EPipeMgr::NO_ERROR)),
      "sensorScenario(%d) get stagger information failed, please check it",
      sensorScenario);
    featureId = decideHdrFeature(featureId, staggerInfo, sensorInfo, debugMsg);
    staggerExpCount = staggerInfo.count;
  }

  // 2. SMVR
  if (sensorInfo.batchNum > 1)
    featureId = decideHighFpsFeature(featureId, sensorInfo.batchNum, debugMsg);

  // 3. M2M
  if (m2m)
    featureId = decideM2mFeature(featureId);

  // 4. Sensor VC feature
  featureId = decideSensorVcFeature(
    featureId, *sensorPipe,
    sensorScenario, sensorInfo.seamlessScenarios, debugMsg);

  // 5. time-shared
  featureId = decideTimeSharedFeature(featureId);

  // 6. fill the calculated feature ID
  newFeatureId = featureId;
}

int64_t PipeMgr::decideHdrFeature(
  int64_t featureId,
  const struct mtk_stagger_info& staggerInfo,
  const struct SensorInfo& sensorInfo,
  std::stringstream* debugMsg) {
  LOGD("staggerInfo.count(%d) with sensorScenario(before:%d, after:%d)",
       staggerInfo.count, sensorInfo.sensorScenario,
       staggerInfo.scenario_id);

  const uint32_t exposureAmount =
    staggerInfo.count > 0 ? staggerInfo.count : 1;

  if (debugMsg)
    *debugMsg << "exposure amount(" << exposureAmount << ") ";
  else
    LOGD("exposure amount(%u)", exposureAmount);

  if ((exposureAmount == 2) || (exposureAmount == 3)) {
    // HDR ON (stagger)
    // decide feature according to the HDR exposure order
    switch (staggerInfo.order[0]) {
      // starting with short exposure
      case IMGSENSOR_STAGGER_EXPOSURE_SE:
        return exposureAmount == 3 ?
               EFeatureId::STAGGER_3_EXPOSURE_SE_ME_LE :
               EFeatureId::STAGGER_2_EXPOSURE_SE_LE;
      // starting with long exposure
      case IMGSENSOR_STAGGER_EXPOSURE_LE:
      default:
        return exposureAmount == 3 ?
               EFeatureId::STAGGER_3_EXPOSURE_LE_ME_SE :
               EFeatureId::STAGGER_2_EXPOSURE_LE_SE;
    }
  } else if (exposureAmount == 1) {
    LOGD("mstream mode(%d)", sensorInfo.mstreamMode);
    if (sensorInfo.mstreamMode > MstreamOrientation::MSTREAM_OFF) {
      // HDR ON (mstream)
      switch (sensorInfo.mstreamMode) {
        case MstreamOrientation::MSTREAM_ORIENT_NE_SE:
          return featureId | EFeatureId::MSTREAM_NE_SE;
        case MstreamOrientation::MSTREAM_ORIENT_SE_NE:
          return featureId | EFeatureId::MSTREAM_SE_NE;
        default:
          return featureId | EFeatureId::NORMAL_FEATURE;
      }
    } else {
      // HDR off
      return EFeatureId::NORMAL_FEATURE;
    }
  } else {
    LOGW("invalid exposure amount(%u), force to normal feature",
      exposureAmount);
    return EFeatureId::NORMAL_FEATURE;
  }
}

int64_t PipeMgr::decideHighFpsFeature(
  int64_t featureId,
  uint32_t batchNum,
  std::stringstream* debugMsg) {
  if (debugMsg)
    *debugMsg << "batch(" << batchNum << ") ";
  else
    LOGD("batch(%u)", batchNum);

  switch (batchNum) {
    case 2:
      return featureId | EFeatureId::HIGHFPS_2_SUBSAMPLE;
    case 4:
      return featureId | EFeatureId::HIGHFPS_4_SUBSAMPLE;
    case 8:
      return featureId | EFeatureId::HIGHFPS_8_SUBSAMPLE;
    case 16:
      return featureId | EFeatureId::HIGHFPS_16_SUBSAMPLE;
    case 32:
      return featureId | EFeatureId::HIGHFPS_32_SUBSAMPLE;
    default:
      return featureId | EFeatureId::NORMAL_FEATURE;
  }
}

int64_t PipeMgr::decideM2mFeature(int64_t featureId) {
  if ((featureId & EFeatureId::VHDR_MASK) ||
      (featureId == EFeatureId::NORMAL_FEATURE))
        return featureId | EFeatureId::OFFLINE_M2M;

    return featureId;
}

int64_t PipeMgr::decideSensorVcFeature(
  int64_t featureId,
  SensorPipe& sensorPipe,
  uint32_t sensorScenario,
  const std::vector<uint32_t>& seamlessScenarios,
  std::stringstream* debugMsg) const {
  (void)debugMsg;

  if (sensorPipe.isSensorVcFeature(sensorScenario, VC_RAW_W_DATA))
    featureId |= EFeatureId::WITH_W_CHANNEL;

  if ((featureId & EFeatureId::WITH_W_CHANNEL) == 0) {
    for (auto scenario : seamlessScenarios) {
      if (!sensorPipe.isSensorVcFeature(scenario, VC_RAW_W_DATA))
        continue;
      featureId |= EFeatureId::WITH_W_CHANNEL;
      break;
    }
  }

  return featureId;
}

int64_t PipeMgr::decideTimeSharedFeature(int64_t featureId) {
  if (forcedTimesharedCamEnable())
    return featureId | EFeatureId::TIMESHARE_GROUP_ID_1;

  return featureId;
}

/**
 * Switch HDR feature during streaming
 *
 * The exposure can be changed in enqueue stage which is a hint of
 * HDR feature change.
 *
 * @param[in] targetExposure: the HDR exposure it is changing to
 * @return status message
 */
int32_t PipeMgr::switchHdrFeature(uint32_t sensorId,
                                  PipeStream& pipeStream,
                                  int32_t targetExposure,
                                  bool fus_only,
                                  int32_t requestFd) {
  if (pipeStream.getEngineType() != EngineType::RAW) {
    LOGE("cannot support non-RAW pipeline");
    return NSCam::toLiteral(EPipeMgr::ERROR);
  }

  DLOGD("targetExposure:%d, fus_only:%d", targetExposure,
        fus_only ? 1 : 0);
  int32_t status = NSCam::toLiteral(EPipeMgr::NO_ERROR);
  int64_t featureId = EFeatureId::NORMAL_FEATURE;
  uint8_t isM2M = 0;
  const auto id = isp7::SensorId(sensorId);
  int64_t check_featureId = featureId_[id] & VHDR_MASK;

  // preprocess
  if (featureId_[id] & OFFLINE_M2M_MASK)
    isM2M = 1;

  if (fus_only)
    featureId = featureId_[id];

  switch (targetExposure) {
    case 1:
      featureId = EFeatureId::NORMAL_FEATURE;
      break;
    case 2:
      if (check_featureId == EFeatureId::NORMAL_FEATURE)
        featureId = EFeatureId::STAGGER_2_EXPOSURE_LE_SE;
      else if (check_featureId == EFeatureId::STAGGER_3_EXPOSURE_LE_ME_SE)
        featureId = EFeatureId::STAGGER_2_EXPOSURE_LE_SE;
      else if (check_featureId == EFeatureId::STAGGER_3_EXPOSURE_SE_ME_LE)
        featureId = EFeatureId::STAGGER_2_EXPOSURE_SE_LE;
      break;
    case 3:
      if (check_featureId == EFeatureId::NORMAL_FEATURE)
        featureId = EFeatureId::STAGGER_3_EXPOSURE_LE_ME_SE;
      else if (check_featureId == EFeatureId::STAGGER_2_EXPOSURE_LE_SE)
        featureId = EFeatureId::STAGGER_3_EXPOSURE_LE_ME_SE;
      else if (check_featureId == EFeatureId::STAGGER_2_EXPOSURE_SE_LE)
        featureId = EFeatureId::STAGGER_3_EXPOSURE_SE_ME_LE;
      break;
    default:
      return NSCam::toLiteral(EPipeMgr::ERROR);
  }

  // post process
  if (isM2M) {
    if ((featureId & EFeatureId::VHDR_MASK) ||
        featureId == (uint64_t)EFeatureId::NORMAL_FEATURE)
      featureId = featureId | static_cast<uint64_t>(EFeatureId::OFFLINE_M2M);
  }

  if (fus_only) {
    if (featureId & EFeatureId::VHDR_MASK)
      featureId =
          featureId | static_cast<uint64_t>(EFeatureId::HDR_MEMORY_SAVING);
  }

  if (featureId_[id] == featureId)
    return status;

  SensorControl control;

  control.id = V4L2_CID_MTK_CAM_FEATURE;
  control.value = featureId;
  control.request_fd = requestFd;

  status = setControl(pipeStream.getEngine(), control, false, false, true);
  if (status != NSCam::toLiteral(EPipeMgr::NO_ERROR))
    return status;

  featureId_[id] = featureId;
  pipeStreamFeatureId_[pipeStream.getEngineId()] = featureId;
  return status;
}

/**
 * Switch M-Stream feature during streaming
 *
 * The exposure can be changed in enqueue stage which is a hint of
 * HDR feature change.
 *
 * @param[in] targetExposure: the HDR exposure it is changing to
 * @param[in] requestFd: v4l2 request id
 * @return status message
 */
int32_t PipeMgr::switchMstreamFeature(uint32_t sensorId,
                                      PipeStream& pipeStream,
                                      int32_t targetExposure,
                                      bool fus_only,
                                      int32_t requestFd) {
  if (pipeStream.getEngineType() != EngineType::RAW) {
    LOGE("cannot support non-RAW pipeline");
    return NSCam::toLiteral(EPipeMgr::ERROR);
  }

  DLOGD("targetExposure:%d, fus_only:%d", targetExposure,
        fus_only ? 1 : 0);

  int32_t status = NSCam::toLiteral(EPipeMgr::NO_ERROR);
  int64_t featureId = EFeatureId::NORMAL_FEATURE;
  const auto id = isp7::SensorId(sensorId);
  int64_t check_featureId = featureId_[id] & VHDR_MASK;
  uint8_t isM2M = 0;
  const auto& pipeline = camsysDeploy_->getPipeline(sensorId);

  if (!pipeline) {
    LOGE("pipeline for sensor(%d) not found", sensorId);
    return NSCam::toLiteral(EPipeMgr::ERROR);
  }

  const auto& sensorInfo = pipeline->getSensorInfo();

  // preprocess
  if (featureId_[id] & OFFLINE_M2M_MASK)
    isM2M = 1;

  if (fus_only)
    featureId = featureId_[id];

  switch (targetExposure) {
    case 1:
      featureId = EFeatureId::NORMAL_FEATURE;
      break;
    case 2:
      if (check_featureId == EFeatureId::NORMAL_FEATURE) {
        if (sensorInfo.mstreamMode == MSTREAM_ORIENT_NE_SE)
          featureId = EFeatureId::MSTREAM_NE_SE;
        else
          featureId = EFeatureId::MSTREAM_SE_NE;
      }
      break;
    default:
      return NSCam::toLiteral(EPipeMgr::ERROR);
  }

  // post process
  if (isM2M) {
    if ((featureId & EFeatureId::VHDR_MASK) ||
        featureId == (uint64_t)EFeatureId::NORMAL_FEATURE)
      featureId = featureId | static_cast<uint64_t>(EFeatureId::OFFLINE_M2M);
  }

  if (fus_only) {
    if (featureId & EFeatureId::VHDR_MASK)
      featureId =
          featureId | static_cast<uint64_t>(EFeatureId::HDR_MEMORY_SAVING);
  }

  if (featureId_[id] == featureId)
    return status;

  SensorControl control;

  control.id = V4L2_CID_MTK_CAM_FEATURE;
  control.value = featureId;
  control.request_fd = requestFd;

  status = setControl(pipeStream.getEngine(), control, false, false, true);
  if (status != NSCam::toLiteral(EPipeMgr::NO_ERROR))
    return status;

  featureId_[id] = featureId;
  pipeStreamFeatureId_[pipeStream.getEngineId()] = featureId;
  return status;
}

/**
 * trigger CAMSYS driver to upate RAW resource
 *
 * @param[in] pipeStream: the PipeStream instance to be updated
 * @param[in] requestFd: v4l2 request id
 * @return status message
 */
int32_t PipeMgr::updateRawResource(PipeStream& pipeStream, int32_t requestFd) {
  if (pipeStream.getEngineType() != EngineType::RAW) {
    LOGE("cannot support non-RAW pipeline");
    return NSCam::toLiteral(EPipeMgr::ERROR);
  }

  int32_t status = NSCam::toLiteral(EPipeMgr::NO_ERROR);

  SensorControl control{.id = V4L2_CID_MTK_CAM_RAW_RESOURCE_UPDATE,
                        .value = 1,
                        .request_fd = requestFd};

  status = setControl(pipeStream.getEngine(), control, false, false, true);
  if (status != NSCam::toLiteral(EPipeMgr::NO_ERROR))
    LOGE("setControl failed: %s", StringProvider::toString(control.id).c_str());

  return status;
}

/**
 * Query current sensor HDR exposure configuration
 *
 * @return exposure amount
 */
int32_t PipeMgr::sensorHdrExposureAmount(uint32_t sensorId) {
  const auto id = isp7::SensorId(sensorId);

  EFeatureId featureId;

  featureId = EFeatureId(((uint64_t)(featureId_[id]) & EFeatureId::VHDR_MASK));

  switch (featureId) {
    case (EFeatureId::STAGGER_2_EXPOSURE_LE_SE):
    case (EFeatureId::STAGGER_2_EXPOSURE_SE_LE):
    case (EFeatureId::MSTREAM_NE_SE):
    case (EFeatureId::MSTREAM_SE_NE):
      return 2;
    case (EFeatureId::STAGGER_3_EXPOSURE_LE_ME_SE):
    case (EFeatureId::STAGGER_3_EXPOSURE_SE_ME_LE):
      return 3;
    case EFeatureId::NORMAL_FEATURE:
    default:
      return 1;  // not HDR sensor
  }
}

/**
 * Query current sensor HDR fusion raw mode
 *
 * @return whether HDR fusion raw mode changes
 */
bool PipeMgr::hdrFusionChange(uint32_t sensorId, bool isFusOnly) {
  const auto id = isp7::SensorId(sensorId);

  DLOGD("current feature:0x%" PRIx64, static_cast<uint64_t>(featureId_[id]));

  auto featureId =
    EFeatureId(((uint64_t)(featureId_[id]) & EFeatureId::VHDR_MASK));

  switch (featureId) {
    case (EFeatureId::STAGGER_2_EXPOSURE_LE_SE):
    case (EFeatureId::STAGGER_2_EXPOSURE_SE_LE):
    case (EFeatureId::MSTREAM_NE_SE):
    case (EFeatureId::MSTREAM_SE_NE):
    case (EFeatureId::STAGGER_3_EXPOSURE_LE_ME_SE):
    case (EFeatureId::STAGGER_3_EXPOSURE_SE_ME_LE): {
      if (featureId_[id] & HDR_MEMORY_SAVING_MASK)
        return (true ^ isFusOnly);
      else
        return (false ^ isFusOnly);
    }
    case EFeatureId::NORMAL_FEATURE:
    default:
      return (false ^ isFusOnly);  // not HDR sensor
  }
}

/**
 * Query current rawpipe HDR exposure configuration
 *
 * @return exposure amount
 */
int32_t PipeMgr::rawpipeHdrExposureAmount(uint32_t rawPipeId) {
  // hdrExposureAmount(rawPipeFeatureId_[rawPipeId]);
  return 0;
}

/**
 * Multiple exposure sensor control setting
 *
 * AE manager uses 10 exposures to present while sensor
 * only needs 5 exposures
 *
 * The mapping relationship is any consecutive ae set that shows
 * in ae_exposure_setting_table will be filled into mtk_hdr_ae
 * from longer to shorter exposure.
 *
 * For example:
 * AE manager has 3 exposure settings [0, 0, 0, 0, 88, 66, 44, 0, 0, 0]
 * means the sensor exposure order [88, 66, 44, 0, 0]
 *
 * @param[in] exposure: multiple exposure data
 * @param[in] requestFd: v4l2 request id
 * @param[in] fus_only: whether to write out processed RAW after FUS only
 * @return status code
 */
int32_t PipeMgr::setExposure(uint32_t sensorId,
                             PipeStream& pipeStream,
                             struct mtk_sensor_driver_control& setting,
                             bool fus_only,
                             int32_t requestFd) {
  int32_t status = NSCam::toLiteral(EPipeMgr::NO_ERROR);
  struct v4l2_ext_control ext_ctrl;
  int32_t expAmount = 0;
  int32_t validSensorAe = 0;
  ae_exposure_setting_table exposure = setting.exposure;
  std::string aeExp;
  std::string aeGain;
  bool hint_only = setting.hint_only;
  bool isFeatureChanged = false;

  if (exposure.cnt == 0) {
    LOGW("no exposure");
    return status;
  }

  memset(&ext_ctrl, 0, sizeof(ext_ctrl));

  auto setSubdevControl = [&](auto&& subdev, auto& ext_ctrl,
                              int32_t requestFd) {
    std::shared_ptr<V4L2Subdevice> subDevice;
    struct media_entity_desc entityDesc;
    subdev->getDevice((std::shared_ptr<V4L2Device>&)subDevice);
    subdev->getEntityDesc(entityDesc);
    DLOGD("%s :subDevice->SetControl :%s",
          entityDesc.name,
          StringProvider::toString((CtrlId)ext_ctrl.id).c_str());

    CAM_ULOGM_ASSERT(subDevice, "Get subDevice fail!");
    return subDevice->SetControl(&ext_ctrl, requestFd);
  };

  if (isSlowMotion(sensorId)) {
    struct mtk_hdr_ae aeCtrl;
    int expAmount = 0;
    int expIdx = 0;
    uint32_t exp_cnt = setting.exposure.cnt;

    aeCtrl.req_id = setting.req_id;

    for (int exp = 0; exp < AE_EXP_MODE_MAX_T; exp++) {
      if (exposure.table[exp].mode <= 0) {
        aeExp += "-|";
        aeGain += "-|";
        continue;
      }

      if (expAmount == exp_cnt)
        continue;

      expAmount++;

      if (validSensorAe + 1 > exposure.cnt)
        break;

      switch (validSensorAe) {
        case static_cast<int>(EMultiExposure::L_EXPOSURE):
          aeCtrl.exposure.le_exposure = exposure.table[exp].exposure_line;
          aeCtrl.gain.le_gain = exposure.table[exp].afe_gain;
          expAmount++;
          break;
        case static_cast<int>(EMultiExposure::M_EXPOSURE):
          aeCtrl.exposure.me_exposure = exposure.table[exp].exposure_line;
          aeCtrl.gain.me_gain = exposure.table[exp].afe_gain;
          expAmount++;
          break;
        case static_cast<int>(EMultiExposure::S_EXPOSURE):
          aeCtrl.exposure.se_exposure = exposure.table[exp].exposure_line;
          aeCtrl.gain.se_gain = exposure.table[exp].afe_gain;
          expAmount++;
          break;
        case static_cast<int>(EMultiExposure::SS_EXPOSURE):
          aeCtrl.exposure.sse_exposure = exposure.table[exp].exposure_line;
          aeCtrl.gain.sse_gain = exposure.table[exp].afe_gain;
          expAmount++;
          break;
        case static_cast<int>(EMultiExposure::SSS_EXPOSURE):
          aeCtrl.exposure.ssse_exposure = exposure.table[exp].exposure_line;
          aeCtrl.gain.ssse_gain = exposure.table[exp].afe_gain;
          expAmount++;
          break;
        default:
          LOGE("Not defined multi-exposure order:%d", exp);
          return -1;
      }

      aeExp += std::to_string(exposure.table[exp].exposure_line) + "|";
      aeGain += std::to_string(exposure.table[exp].afe_gain) + "|";
      validSensorAe++;
      expIdx++;
    }

    if (validSensorAe == 0) {
      LOGD("no valid exposure");
      return status;
    }

    ext_ctrl.id = V4L2_CID_MTK_STAGGER_AE_CTRL;
    ext_ctrl.size = sizeof(aeCtrl);
    ext_ctrl.ptr = &aeCtrl;

    if (!hint_only) {
      auto subDevEntity =
        sensorPipes_[isp7::SensorId(sensorId)]->getSensor();
      status = setSubdevControl(subDevEntity, ext_ctrl, requestFd);
      if (status != NSCam::toLiteral(EPipeMgr::NO_ERROR)) {
        LOGE("%s : SetControl :%s with exposure cluster failed error:%s",
            __FUNCTION__, StringProvider::toString((CtrlId)ext_ctrl.id).c_str(),
            strerror(errno));
        return status;
      }
    }
  } else if (isMstream(sensorId)) {
    struct mtk_cam_mstream_exposure camAeCtrl;
    struct mtk_hdr_ae aeCtrl;
    int expAmount = 0;
    int expIdx = 0;
    uint32_t exp_cnt = setting.exposure.cnt;

    aeCtrl.req_id = setting.req_id;
    camAeCtrl.req_id = setting.req_id;

    if (sensorPipes_[isp7::SensorId(sensorId)]->pipeStream_) {
      // hdr feature change by comparison of
      // sensor capable exp amount and featureid
      if (sensorCapableExposureNum_[isp7::SensorId(sensorId)] == 1) {
        // ISP HDR (camsys multiple exposure, sensor single exposure)
        if ((exp_cnt != sensorHdrExposureAmount(sensorId)) ||
            hdrFusionChange(sensorId, fus_only)) {
          switchMstreamFeature(sensorId, pipeStream, exp_cnt, fus_only,
                              requestFd);
          isFeatureChanged = true;
        }
      }
    } else {
      LOGW("no pipestream for sensorpipe(%d) to switch mstream feature",
          sensorId);
    }

    // after feature switch, check it again before set exposure ctrl
    if (isMstream(sensorId)) {
      for (int exp = 0; exp < AE_EXP_MODE_MAX_T; exp++) {
        if (exposure.table[exp].mode <= 0) {
          aeExp += "-|";
          aeGain += "-|";
          continue;
        }

        if (expAmount == sensorHdrExposureAmount(sensorId))
          continue;

        expAmount++;

        // idx-0 for NE, idx-1 for SE
        camAeCtrl.exposure[expIdx].shutter = exposure.table[exp].exposure_line;
        camAeCtrl.exposure[expIdx].gain = exposure.table[exp].afe_gain;

        aeExp += std::to_string(exposure.table[exp].exposure_line) + "|";
        aeGain += std::to_string(exposure.table[exp].afe_gain) + "|";

        validSensorAe++;
        expIdx++;
      }

      if (validSensorAe == 0) {
        LOGD("no valid exposure");
        return status;
      }

      ext_ctrl.id = V4L2_CID_MTK_CAM_MSTREAM_EXPOSURE;
      ext_ctrl.size = sizeof(camAeCtrl);
      ext_ctrl.ptr = &camAeCtrl;
    } else {
      for (int exp = 0; exp < AE_EXP_MODE_MAX_T; exp++) {
        if (exposure.table[exp].mode <= 0) {
          aeExp += "-|";
          aeGain += "-|";
          continue;
        }

        if (validSensorAe + 1 > exposure.cnt)
          break;

        switch (validSensorAe) {
          case static_cast<int>(EMultiExposure::L_EXPOSURE):
            aeCtrl.exposure.le_exposure = exposure.table[exp].exposure_line;
            aeCtrl.gain.le_gain = exposure.table[exp].afe_gain;
            expAmount++;
            break;
          case static_cast<int>(EMultiExposure::M_EXPOSURE):
            aeCtrl.exposure.me_exposure = exposure.table[exp].exposure_line;
            aeCtrl.gain.me_gain = exposure.table[exp].afe_gain;
            expAmount++;
            break;
          case static_cast<int>(EMultiExposure::S_EXPOSURE):
            aeCtrl.exposure.se_exposure = exposure.table[exp].exposure_line;
            aeCtrl.gain.se_gain = exposure.table[exp].afe_gain;
            expAmount++;
            break;
          case static_cast<int>(EMultiExposure::SS_EXPOSURE):
            aeCtrl.exposure.sse_exposure = exposure.table[exp].exposure_line;
            aeCtrl.gain.sse_gain = exposure.table[exp].afe_gain;
            expAmount++;
            break;
          case static_cast<int>(EMultiExposure::SSS_EXPOSURE):
            aeCtrl.exposure.ssse_exposure = exposure.table[exp].exposure_line;
            aeCtrl.gain.ssse_gain = exposure.table[exp].afe_gain;
            expAmount++;
            break;
          default:
            LOGE("Not defined multi-exposure order:%d", exp);
            return -1;
        }

        aeExp += std::to_string(exposure.table[exp].exposure_line) + "|";
        aeGain += std::to_string(exposure.table[exp].afe_gain) + "|";

        validSensorAe++;
      }

      if (validSensorAe == 0) {
        LOGD("no valid exposure");
        return status;
      }

      ext_ctrl.id = V4L2_CID_MTK_STAGGER_AE_CTRL;
      ext_ctrl.size = sizeof(aeCtrl);
      ext_ctrl.ptr = &aeCtrl;
    }

    if (!hint_only) {
      /* when reqeust_fd(-1) means not streamon, perhaps initial setting */
      bool initial_setting = false;
      if (requestFd == -1) {
        LOGW("no pipestream, perhaps initial setting");
        initial_setting = true;
      }

      auto subDevEntity =
          isMstream(sensorId)
              ? (initial_setting
              ? sensorPipes_[isp7::SensorId(sensorId)]->getSensor()
              : pipeStream.getEngine())
              : sensorPipes_[isp7::SensorId(sensorId)]->getSensor();
      status = setSubdevControl(subDevEntity, ext_ctrl, requestFd);
      if (status != NSCam::toLiteral(EPipeMgr::NO_ERROR)) {
        LOGE("%s : SetControl :%s with exposure cluster failed error:%s",
            __FUNCTION__, StringProvider::toString((CtrlId)ext_ctrl.id).c_str(),
            strerror(errno));
        return status;
      }
    }
  } else {  // Normal/Stagger/MStream(1exp->2exp)
    struct mtk_cam_mstream_exposure camAeCtrl;
    struct mtk_hdr_ae aeCtrl;
    struct mtk_seamless_switch_param switchCtrl;
    aeCtrl.actions = 0;

    aeCtrl.req_id = setting.req_id;
    camAeCtrl.req_id = setting.req_id;

    for (int exp = 0; exp < AE_EXP_MODE_MAX_T; exp++) {
      if (exposure.table[exp].mode <= 0) {
        aeExp += "-|";
        aeGain += "-|";
        continue;
      }

      if (validSensorAe + 1 > exposure.cnt)
        break;

      switch (validSensorAe) {
        case static_cast<int>(EMultiExposure::L_EXPOSURE):
          aeCtrl.exposure.le_exposure = exposure.table[exp].exposure_line;
          aeCtrl.gain.le_gain = exposure.table[exp].afe_gain;
          expAmount++;
          break;
        case static_cast<int>(EMultiExposure::M_EXPOSURE):
          aeCtrl.exposure.me_exposure = exposure.table[exp].exposure_line;
          aeCtrl.gain.me_gain = exposure.table[exp].afe_gain;
          expAmount++;
          break;
        case static_cast<int>(EMultiExposure::S_EXPOSURE):
          aeCtrl.exposure.se_exposure = exposure.table[exp].exposure_line;
          aeCtrl.gain.se_gain = exposure.table[exp].afe_gain;
          expAmount++;
          break;
        case static_cast<int>(EMultiExposure::SS_EXPOSURE):
          aeCtrl.exposure.sse_exposure = exposure.table[exp].exposure_line;
          aeCtrl.gain.sse_gain = exposure.table[exp].afe_gain;
          expAmount++;
          break;
        case static_cast<int>(EMultiExposure::SSS_EXPOSURE):
          aeCtrl.exposure.ssse_exposure = exposure.table[exp].exposure_line;
          aeCtrl.gain.ssse_gain = exposure.table[exp].afe_gain;
          expAmount++;
          break;
        default:
          LOGE("Not defined multi-exposure order:%d", exp);
          return -1;
      }

      aeExp += std::to_string(exposure.table[exp].exposure_line) + "|";
      aeGain += std::to_string(exposure.table[exp].afe_gain) + "|";

      validSensorAe++;
    }

    if (validSensorAe == 0) {
      LOGD("no valid exposure");
      return status;
    }

    // hdr feature change by comparison of
    // sensor capable exp amount and featureid
    if (sensorPipes_[isp7::SensorId(sensorId)]->pipeStream_) {
      if (sensorCapableExposureNum_[isp7::SensorId(sensorId)] == 1) {
        // ISP HDR (camsys multiple exposure, sensor single exposure)
        // seamless switch only when exp amount or raw fusion mode changes
        if ((expAmount != sensorHdrExposureAmount(sensorId)) ||
            hdrFusionChange(sensorId, fus_only)) {
          switchMstreamFeature(sensorId, pipeStream, expAmount, fus_only,
                               requestFd);
          isFeatureChanged = true;
        } else if (setting.sensor_scenario > -1) {
          updateRawResource(pipeStream, requestFd);
        }
      } else {
        // sensor real HDR (sensor multiple exposure)
        // seamless switch only when exp amount or raw fusion mode changes
        if ((expAmount != sensorHdrExposureAmount(sensorId)) ||
            hdrFusionChange(sensorId, fus_only)) {
          switchHdrFeature(sensorId, pipeStream, expAmount, fus_only,
                           requestFd);
          isFeatureChanged = true;
        }
      }
    } else {
      LOGW("no pipestream for sensorpipe(%d) to switch hdr feature", sensorId);
    }

    if (isMstream(sensorId)) {
      int expIdx;

      expAmount = 0;
      for (int exp = 0; exp < AE_EXP_MODE_MAX_T; exp++) {
        if (exposure.table[exp].mode <= 0)
          continue;

        if (expAmount == sensorHdrExposureAmount(sensorId))
          continue;

        expAmount++;

        // idx-0 for NE, idx-1 for SE
        camAeCtrl.exposure[expIdx].shutter = exposure.table[exp].exposure_line;
        camAeCtrl.exposure[expIdx].gain = exposure.table[exp].afe_gain;

        expIdx++;
      }

      ext_ctrl.id = V4L2_CID_MTK_CAM_MSTREAM_EXPOSURE;
      ext_ctrl.size = sizeof(camAeCtrl);
      ext_ctrl.ptr = &camAeCtrl;
    } else {
        if (setting.sensor_scenario > -1) {
          // seamless switch
          LOGD("start seamless switch to sensorScenario(%d)",
               setting.sensor_scenario);

          switchCtrl.target_scenario_id = setting.sensor_scenario;
          switchCtrl.ae_ctrl[0] = aeCtrl;

          ext_ctrl.id = V4L2_CID_START_SEAMLESS_SWITCH;
          ext_ctrl.size = sizeof(switchCtrl);
          ext_ctrl.ptr = &switchCtrl;
        } else {
          if (setting.extend_frame_length > 0) {
            LOGD("extend frame length:%d", setting.extend_frame_length);
            aeCtrl.actions = setting.extend_frame_length;
          }

          ext_ctrl.id = V4L2_CID_MTK_STAGGER_AE_CTRL;
          ext_ctrl.size = sizeof(aeCtrl);
          ext_ctrl.ptr = &aeCtrl;
        }
    }

    if (!hint_only) {
      auto subDevEntity =
          isMstream(sensorId)
              ? pipeStream.getEngine()
              : sensorPipes_[isp7::SensorId(sensorId)]->getSensor();
      status = setSubdevControl(subDevEntity, ext_ctrl, requestFd);
      if (status != NSCam::toLiteral(EPipeMgr::NO_ERROR)) {
        LOGE("%s : setControl :%s with exposure cluster failed error:%s",
            __FUNCTION__, StringProvider::toString((CtrlId)ext_ctrl.id).c_str(),
            strerror(errno));
        return status;
      }
    }
  }

  // raw switch or seamless switch causes feature change,
  // set only once on the 1st frame
  if (!isFeatureChanged && requestFd != -1) {
    if (pipeStream.getEngineType() == EngineType::RAW &&
          pipeStream.isFeatureChanging(requestFd)) {
      SensorControl control;
      int64_t featureId = pipeStreamFeatureId_[pipeStream.getEngineId()];

      control.id = V4L2_CID_MTK_CAM_FEATURE;
      control.value = featureId;
      control.request_fd = requestFd;

      status = setControl(pipeStream.getEngine(), control,
          false, false, true);
      if (status != NSCam::toLiteral(EPipeMgr::NO_ERROR))
        return status;
      LOGD("raw switch/seamless switch to V4L2_CID_MTK_CAM_FEATURE(0x%x)",
        featureId);
      pipeStream.featureChanging(false);
    }
  }

  DLOGD("exposure(%s) gain(%s)", aeExp.c_str(), aeGain.c_str());

  return status;
}

/**
 * Trybuild the pde information
 *
 * Send the setting (try_ctrl) to the kernel and query (get_ctrl) the
 * calculaeted pde information.
 *
 * @param[in] subDevEntity: subdevice entity
 * @param[out] pdeInfo: the pde information after try control
 * @return: status message
 */
int32_t PipeMgr::tryPDEInformation(SharedMediaEntity subDevEntity,
                                   PDEInfo &pdeInfo) {
  int32_t status = NSCam::toLiteral(EPipeMgr::NO_ERROR);
  struct mtk_cam_pde_info camPdeInfo[CAM_CTRL_NUM];
  struct v4l2_ext_control ext_ctrl;

  // 1. try
  memset(&ext_ctrl, 0, sizeof(ext_ctrl));
  ext_ctrl.id = V4L2_CID_MTK_CAM_PDE_INFO;
  ext_ctrl.size = sizeof(camPdeInfo);
  ext_ctrl.ptr = &camPdeInfo;
  camPdeInfo[CAM_TRY_CTRL].pdo_max_size = max_pdo_size_;
  camPdeInfo[CAM_TRY_CTRL].pdi_max_size = max_pdi_size_;
  status = tryControl(subDevEntity, &ext_ctrl);
  if (status != NSCam::toLiteral(EPipeMgr::NO_ERROR)) {
    LOGE("PDE: try pdo/pdi max size(%d/%d) error",
         camPdeInfo[CAM_TRY_CTRL].pdo_max_size,
         camPdeInfo[CAM_TRY_CTRL].pdi_max_size);
    pdeInfo.supported = false;
    return status;
  }

  // 2. get
  memset(&ext_ctrl, 0, sizeof(ext_ctrl));
  ext_ctrl.id = V4L2_CID_MTK_CAM_PDE_INFO;
  ext_ctrl.size = sizeof(camPdeInfo);
  ext_ctrl.ptr = &camPdeInfo;
  status = getControl(subDevEntity, &ext_ctrl);
  if (status != NSCam::toLiteral(EPipeMgr::NO_ERROR)) {
    LOGE("PDE: get pdeinfo error");
    pdeInfo.supported = false;
    return status;
  }

  // 3. check
  LOGD("PDE:%s: TRY pdo/pdi/offset/metacfg/meta0: %d/%d/%d/%d/%d", __func__,
       camPdeInfo[CAM_TRY_CTRL].pdo_max_size,
       camPdeInfo[CAM_TRY_CTRL].pdi_max_size,
       camPdeInfo[CAM_TRY_CTRL].pd_table_offset,
       camPdeInfo[CAM_TRY_CTRL].meta_cfg_size,
       camPdeInfo[CAM_TRY_CTRL].meta_0_size);

  if (camPdeInfo[CAM_TRY_CTRL].pd_table_offset) {  // success
    pdeInfo.supported = true;
    pdeInfo.pdo_max_size = camPdeInfo[CAM_TRY_CTRL].pdo_max_size;
    pdeInfo.pdi_max_size = camPdeInfo[CAM_TRY_CTRL].pdi_max_size;
    pdeInfo.table_offset = camPdeInfo[CAM_TRY_CTRL].pd_table_offset;
    pdeInfo.meta_cfg_size = camPdeInfo[CAM_TRY_CTRL].meta_cfg_size;
    pdeInfo.meta_0_size = camPdeInfo[CAM_TRY_CTRL].meta_0_size;
  } else {
    pdeInfo.supported = false;
  }

  return status;
}

/**
 * Config the pde information
 *
 * Update the pde size information to the sensor and set the size to the kernel.
 *
 * @param[in] subDevEntity: subdevice entity
 * @param[in] pdeInfoResult: the valid pde information from trybuild
 * @return: status message
 */
int32_t PipeMgr::configPDEInformation(SharedMediaEntity subDevEntity,
                                      PDEInfo &pdeInfoResult) {
  int32_t status = NSCam::toLiteral(EPipeMgr::NO_ERROR);
  struct mtk_cam_pde_info camPdeInfo[CAM_CTRL_NUM];
  struct v4l2_ext_control ext_ctrl;

  // 1. set
  memset(&ext_ctrl, 0, sizeof(ext_ctrl));
  ext_ctrl.id = V4L2_CID_MTK_CAM_PDE_INFO;
  ext_ctrl.size = sizeof(camPdeInfo);
  ext_ctrl.ptr = &camPdeInfo;

  // 2. check result
  if (pdeInfoResult.supported) {  // set pde
    if (pdeInfoResult.pdo_max_size != max_pdo_size_ ||
        pdeInfoResult.pdi_max_size != max_pdi_size_ ||
        !pdeInfoResult.table_offset || !pdeInfoResult.meta_cfg_size||
        !pdeInfoResult.meta_0_size)
      LOGW("PDE: wrong pdo/pdi/offset/metacfg/meta0: %d/%d/%d/%d/%d",
            pdeInfoResult.pdo_max_size, pdeInfoResult.pdi_max_size,
            pdeInfoResult.table_offset, pdeInfoResult.meta_cfg_size,
            pdeInfoResult.meta_0_size);
    camPdeInfo[CAM_SET_CTRL].pdo_max_size = max_pdo_size_;
    camPdeInfo[CAM_SET_CTRL].pdi_max_size = max_pdi_size_;
    camPdeInfo[CAM_TRY_CTRL].pdo_max_size = max_pdo_size_;
    camPdeInfo[CAM_TRY_CTRL].pdi_max_size = max_pdi_size_;
    pdeInfoResult.pdo_max_size = max_pdo_size_;
    pdeInfoResult.pdi_max_size = max_pdi_size_;
  } else {  // reset pde
    memset(camPdeInfo, 0, sizeof(*camPdeInfo));
    LOGD("PDE:%s: reset pde", __func__);
  }

  status = setControl(subDevEntity, &ext_ctrl);
  if (status != NSCam::toLiteral(EPipeMgr::NO_ERROR)) {
    LOGE("PDE: set pdo/pdi max size(%d/%d) error",
         camPdeInfo[CAM_SET_CTRL].pdo_max_size,
         camPdeInfo[CAM_SET_CTRL].pdi_max_size);
    return status;
  }

  // 3. get
  memset(&ext_ctrl, 0, sizeof(ext_ctrl));
  ext_ctrl.id = V4L2_CID_MTK_CAM_PDE_INFO;
  ext_ctrl.size = sizeof(camPdeInfo);
  ext_ctrl.ptr = &camPdeInfo;
  status = getControl(subDevEntity, &ext_ctrl);
  if (status != NSCam::toLiteral(EPipeMgr::NO_ERROR)) {
    LOGE("PDE: get pdeinfo error");
    return status;
  }

  // 4. check
  LOGD("PDE:%s: SET pdo/pdi/offset/metacfg/meta0: %d/%d/%d/%d/%d", __func__,
       camPdeInfo[CAM_SET_CTRL].pdo_max_size,
       camPdeInfo[CAM_SET_CTRL].pdi_max_size,
       camPdeInfo[CAM_SET_CTRL].pd_table_offset,
       camPdeInfo[CAM_SET_CTRL].meta_cfg_size,
       camPdeInfo[CAM_SET_CTRL].meta_0_size);

  return status;
}

/**
 * Get the PDE table offset fo meta config buffer
 *
 * The main purpose is to get the pde table offset of meta config buffer
 * from kernel.
 *
 * @param[in] subDevEntity: subdevice of raw
 * @param[in] buf_state: the prepared buffer of video device
 * @param[out] buf_state: the pde information after try control
 * @return: status message
 */
int32_t PipeMgr::getPDEInformation(SharedMediaEntity subDevEntity,
                                   PDEInfo &pdeInfo, int buf_state) {
  int32_t status = NSCam::toLiteral(EPipeMgr::NO_ERROR);
  int pde_buf_rdy = 1 << NODE_ID_META_STATS_CFG | 1 << NODE_ID_META_STATS_0;
  struct mtk_cam_pde_info camPdeInfo[CAM_CTRL_NUM];
  struct v4l2_ext_control ext_ctrl;

  if (buf_state == (buf_state & pde_buf_rdy)) {
    memset(&ext_ctrl, 0, sizeof(ext_ctrl));
    ext_ctrl.id = V4L2_CID_MTK_CAM_PDE_INFO;
    ext_ctrl.size = sizeof(camPdeInfo);
    ext_ctrl.ptr = &camPdeInfo;

    status = getControl(subDevEntity, &ext_ctrl);
    if (status != NSCam::toLiteral(EPipeMgr::NO_ERROR)) {
      LOGE("PDE: get pdeinfo error");
      return status;
    }

    pdeInfo.table_offset = camPdeInfo[CAM_SET_CTRL].pd_table_offset;
    pdeInfo.meta_cfg_size = camPdeInfo[CAM_SET_CTRL].meta_cfg_size;
    pdeInfo.meta_0_size = camPdeInfo[CAM_SET_CTRL].meta_0_size;

    LOGD("PDE:%s: final pdo/pdi/offset/metacfg/meta0: %d/%d/%d/%d/%d",
          __func__, pdeInfo.pdo_max_size, pdeInfo.pdi_max_size,
          pdeInfo.table_offset, pdeInfo.meta_cfg_size, pdeInfo.meta_0_size);
  } else {
    DLOGD("PDE: meta_cfg/meta0 is not ready, buf_state(0x%x)", buf_state);
  }

  return status;
}

/**
 * Get the SensorPipe implementation according to schema
 *
 * @return: SensorPipe implementation
 */
std::shared_ptr<SensorPipe> PipeMgr::getSensorPipe(
  uint32_t sensorId, uint32_t pipelineSchema) {
  // TODO(MTK): check if need a lock
  auto schema = pipelineSchema & PIPELINE_MASK;
  return ((schema == SENSOR_RAW_PIPELINE) ||
          (schema == SENSOR_YUV_PIPELINE)) ?
           sensorPipes_.at(isp7::SensorId(sensorId)) :
           sensorExternalIspPipes_.at(isp7::SensorId(sensorId));
}

/**
 * Get feature ID according to schema
 *
 * @return: feature ID
 */
int PipeMgr::getFeatureId(int featureId, uint32_t pipelineSchema) {
  if (!mUseExternalIsp)
    return featureId;

  switch (pipelineSchema & PIPELINE_MASK) {
    case EXT_ISP_RAW_PIPELINE:
      return EFeatureId::EXT_ISP_CUS_1;
    case EXT_ISP_YUV_PIPELINE:
      return EFeatureId::EXT_ISP_CUS_2;
    default:
      return featureId;
  }
}

uint32_t PipeMgr::getRawPad(uint32_t nodeId) {
  switch (nodeId) {
    case NODE_ID_META_STATS_CFG:
      return MTK_RAW_META_IN;
      break;
    case NODE_ID_RAWI_2:
      return MTK_RAW_RAWI_2_IN;
      break;
    case NODE_ID_RAWI_3:
      return MTK_RAW_RAWI_3_IN;
      break;
    case NODE_ID_MAIN_STREAM:
      return MTK_RAW_MAIN_STREAM_OUT;
      break;
    case NODE_ID_YUVO_1:
      return MTK_RAW_YUVO_1_OUT;
      break;
    case NODE_ID_YUVO_2:
      return MTK_RAW_YUVO_2_OUT;
      break;
    case NODE_ID_YUVO_3:
      return MTK_RAW_YUVO_3_OUT;
      break;
    case NODE_ID_YUVO_4:
      return MTK_RAW_YUVO_4_OUT;
      break;
    case NODE_ID_YUVO_5:
      return MTK_RAW_YUVO_5_OUT;
      break;
    case NODE_ID_DRZS4NO_1:
      return MTK_RAW_DRZS4NO_1_OUT;
      break;
    case NODE_ID_DRZS4NO_2:
      return MTK_RAW_DRZS4NO_2_OUT;
      break;
    case NODE_ID_DRZS4NO_3:
      return MTK_RAW_DRZS4NO_3_OUT;
      break;
    case NODE_ID_RZH1N2TO_1:
      return MTK_RAW_RZH1N2TO_1_OUT;
      break;
    case NODE_ID_RZH1N2TO_2:
      return MTK_RAW_RZH1N2TO_2_OUT;
      break;
    case NODE_ID_RZH1N2TO_3:
      return MTK_RAW_RZH1N2TO_3_OUT;
      break;
    case NODE_ID_META_STATS_0:
      return MTK_RAW_META_OUT_0;
      break;
    case NODE_ID_META_STATS_1:
      return MTK_RAW_META_OUT_1;
      break;
    case NODE_ID_META_STATS_2:
      return MTK_RAW_META_OUT_2;
      break;
    case NODE_ID_SVIMGO_1:
      return MTK_RAW_MAIN_STREAM_SV_1_OUT;
      break;
    case NODE_ID_SVIMGO_2:
      return MTK_RAW_MAIN_STREAM_SV_2_OUT;
      break;
    case NODE_ID_EXTMETA_STATS_0:
      return MTK_RAW_META_SV_OUT_0;
      break;
    case NODE_ID_EXTMETA_STATS_1:
      return MTK_RAW_META_SV_OUT_1;
      break;
    case NODE_ID_EXTMETA_STATS_2:
      return MTK_RAW_META_SV_OUT_2;
      break;
    default:
      LOGW("%s node id is not supported", __FUNCTION__);
      return 0;
      break;
  }
}

/**
 * Try build camsys deployment
 *
 * A camsys deployment build-up is according to each and every pipeline
 * deployment configuration.
 *
 * Use this try-build interface to probe if any deployment can go wrong
 * before actually configure it.
 *
 * For TWIN preference, please add priority pipeline first in deployment
 * since Camsys 6S can only supports 1 stream with TWIN capability.
 *
 * This includes:
 * 1. Test pattern control setting
 * 2. Link setup
 * 3. Resource control
 * 4. Bus and image output format setting
 * 5. Topology establishment
 *
 * @param[in] deployment: the camsys deployment to be built
 * @param[out] resultDeployment: build result to show only sensor/imgo/rrzo
 *      parameters if change
 * @return status code: map of <uid, tuple of <sensorid, m2mid, build status>>
 */
IPipeMgr::PipelineDeployStatus PipeMgr::tryBuild(
    std::shared_ptr<ICamsysDeployment> const& deployment,
    std::shared_ptr<ICamsysDeployment>& resultDeployment) {
  CAM_TRACE_NAME("PipeMgr.tryBuild");

  PipelineDeployStatus buildStatus;

  // do nothing if either deployment or resultDeployment is invalid
  if (UNLIKELY(!deployment || !resultDeployment)) {
    if (!deployment)
      LOGE("deployment instance is null");

    if (!resultDeployment)
      LOGE("deployment result instance is null");

    buildStatus.insert(
        std::make_pair(0, std::make_tuple(NO_SENSOR, -1, -EINVAL)));
    return buildStatus;
  }

  std::shared_ptr<CamsysDeployment> camDeploy = deployment->dyna_cast();
  // sensor's source pad and seninf's sink pad would be set only by
  // CHANNEL_ID_IMG0 do sort to make sure this would be done first
  camDeploy->sort();
  const auto& pipelines = camDeploy->getPipelines();
  // do nothing if the amount of PipelineDeployment is
  // not equal to pipeline amount.
  if (UNLIKELY(pipelines.size() != camDeploy->getPipelineAmount())) {
    LOGW("pipeline amount(%zu) not match "
         "supported sensor x channel + m2m amount(%d)",
         pipelines.size(), camDeploy->getPipelineAmount());
    buildStatus.insert(std::make_pair(0,
                       std::make_tuple(NO_SENSOR, -1, -EINVAL)));
    return buildStatus;
  }

  DLOGD("pipeline amount(%u) in camsys deployment",
    deployment->getPipelineAmount());

  // start try build
  std::lock_guard<std::mutex> _l(lock_);

  uint32_t enablePipeAmount = 0;
  int32_t status = NSCam::toLiteral(EPipeMgr::NO_ERROR);
  int32_t resourceStatus;

  for (const auto& pipeline : pipelines) {
    const auto sensorId = isp7::SensorId(pipeline->getSensorId());
    bool ism2m = false;

    // initialize status for each pipeline calculation
    resourceStatus = RESULT_ID_INIT_VALUE;

    for (StreamInfo& info : pipeline->getStreamInfo()) {
      if (info.nodeId == NODE_ID_RAWI_2) {
        ism2m = true;
        break;
      }
    }

    // skip pipeline deployment without having a valid sensor ID
    // and is not m2m which is treated as a no-input invalid pipeline
    if (sensorId == NO_SENSOR && !ism2m)
      continue;

    // format negotiation
    struct v4l2_subdev_format format = {};
    format.format.colorspace = 0;  // default value

    if (sensorId != NO_SENSOR) {
      status = tryBuildSensor(*pipeline, format, buildStatus);
      if (status != NSCam::toLiteral(EPipeMgr::NO_ERROR))
        continue;
    }

    bool pureM2m = false;

    if (sensorId == NO_SENSOR && ism2m)
      pureM2m = true;

    uint32_t uniqid = pipeline->getUid();
    int32_t m2mid = pipeline->getM2mId();
    if (pureM2m) {
      status = tryBuildPipeline(*pipeline, *resultDeployment, resourceStatus,
                                buildStatus);
    } else {
      status = tryBuildPipeline(*pipeline, format, ism2m, *resultDeployment,
                                resourceStatus, buildStatus);
    }
    if (status != NSCam::toLiteral(EPipeMgr::NO_ERROR))
      continue;

    enablePipeAmount++;

    bool found = false;
    if (pureM2m) {
      for (auto& [uid, t] : buildStatus) {
        // std::tuple<sid, mid, status>
        if (std::get<1>(t) == m2mid && uid == uniqid) {
          std::get<2>(t) |= resourceStatus;
          found = true;
        }
      }

      if (!found) {
        buildStatus.insert(std::make_pair(
            uniqid, std::make_tuple(NO_SENSOR, m2mid, resourceStatus)));
      }
    } else {
      for (auto& [uid, t] : buildStatus) {
        // std::tuple<sid, mid, status>
        if (std::get<0>(t) == sensorId && uid == uniqid) {
          std::get<2>(t) |= resourceStatus;
          found = true;
        }
      }

      if (!found) {
        buildStatus.insert(std::make_pair(
            uniqid, std::make_tuple(sensorId, -1, resourceStatus)));
      }
    }
  }

  // mark build status to error if no available pipeline
  if (enablePipeAmount == 0) {
    LOGE("no available pipeline to build");
    buildStatus.insert(
        std::make_pair(0, std::make_tuple(NO_SENSOR, -1, -EINVAL)));
  }

  return buildStatus;
}

/**
 * Configure the camsys deployment with a request license
 *
 * This operation is similar to build but with buffer setup and test pattern
 * control and is for any change after streaming starts.
 *
 * It includes:
 * 1. Link setup
 * 2. Resource control
 * 3. Bus and image output format setting
 * 4. RequestLicense binding
 * 5. Buffer setup
 *
 * Per CAMSYS kernel driver's requirement, the request license is useless
 * for pipeline configuration before PipeMgr::start().
 * Therefore, the request file descriptor's value is forced to be -1 under
 * the forementioned scenario instead.
 *
 * @param deployment: the camsys deployment to configure for the next frame
 * @param reqlicense: the request license to bind for the next frame
 * @return status code: map of <sensorid, build status>
 */
IPipeMgr::PipelineDeployStatus PipeMgr::configure(
    std::shared_ptr<ICamsysDeployment> const& deployment,
    std::unique_ptr<IRequestLicense> const& reqLicense) {
  CAM_TRACE_NAME("PipeMgr.configure");

  PipelineDeployStatus configureStatus;

  std::shared_ptr<CamsysDeployment> camDeploy = deployment->dyna_cast();
  // sensor's source pad and seninf's sink pad would be set only by
  // CHANNEL_ID_IMG0 do sort to make sure this would be done first
  camDeploy->sort();
  const auto& pipelines = camDeploy->getPipelines();
  // do nothing if the amount of PipelineDeployment is
  // not equal to that of CamsysDeployment.
  if (UNLIKELY(pipelines.size() != deployment->getPipelineAmount())) {
    LOGE("pipeline amount(%lu) not match sensor x channel + m2m amount(%d)",
         pipelines.size(), deployment->getPipelineAmount());
    configureStatus.insert(std::make_pair(0,
                           std::make_tuple(NO_SENSOR, -1, -EINVAL)));
    return configureStatus;
  }

  // start configuration
  std::lock_guard<std::mutex> _l(lock_);

  uint32_t enablePipeAmount = 0;
  int32_t status = NSCam::toLiteral(EPipeMgr::NO_ERROR);

  // bind request if exists
  const int32_t requestFd = reqLicense ? reqLicense->getFD() : -1;

  trySparePipe(deployment, requestFd);

  // update current camsys deployment
  camsysDeploy_ = deployment;

  // configure link and format if any
  for (const auto& pipeline : pipelines) {
    // skip pipeline deployment without having a valid sensor ID
    const auto sensorId = isp7::SensorId(pipeline->getSensorId());
    bool ism2m = false;

    for (StreamInfo& info : pipeline->getStreamInfo()) {
      if (info.nodeId == NODE_ID_RAWI_2) {
        ism2m = true;
        break;
      }
    }

    // skip pipeline deployment without having a valid sensor ID
    // and is not m2m which is treated as a no-input invalid pipeline
    if (sensorId == NO_SENSOR && !ism2m)
      continue;

    // get pipeline information
    const auto& sensorInfo = pipeline->getSensorInfo();
    int nodeCnt = pipeline->getStreamInfo().size();
    const bool isSensorOnly = nodeCnt == 0;

    LOGD(
        "pipeline(isKeep(%d)): sensor(Id(%d)|bypassSensor(%d)) channelId(%d) "
        "streamInfo(%d) requestFd(%d) schema(0x%x) "
        "%s",
        pipeline->isKeep() ? 1 : 0, sensorId, sensorInfo.bypass ? 1 : 0,
        pipeline->getChannelId(), nodeCnt, requestFd,
        pipeline->getPipelineSchema(),
        isSensorOnly ? "sensor-only" : "");

    // NOTE: Such condition ends up in NO OPERATION status for the image sensor,
    // which occurs fatal error later.
    if (isSensorOnly && sensorInfo.bypass) {
      LOGW("sensor-only configuration while bypassing it, "
           "please check it");
    }

    if (pipeline->isKeep())
      continue;

    // format negotiation
    struct v4l2_subdev_format format;

    bool pureM2m = false;
    if (sensorId == NO_SENSOR && ism2m)
      pureM2m = true;

    if (!pureM2m) {
        status = configSensor(pipeline, requestFd, format);
        if (status != NSCam::toLiteral(EPipeMgr::NO_ERROR)) {
          configureStatus.insert(std::make_pair(
              pipeline->getUid(), std::make_tuple(sensorId, -1, -EINVAL)));
          continue;
        }

        DLOGD("wxh(%ux%u, 0x%08x) pad(%u) colorspace(%d)", format.format.width,
              format.format.height, format.format.code, format.pad,
              format.format.colorspace);
    }

    if (pureM2m) {
      status = configPipeline(pipeline, requestFd, configureStatus);
      if (status != NSCam::toLiteral(EPipeMgr::NO_ERROR)) {
        configureStatus.insert(std::make_pair(
            pipeline->getUid(),
            std::make_tuple(NO_SENSOR, pipeline->getM2mId(), -EINVAL)));
        continue;
      }
    } else {
      status =
          configPipeline(format, pipeline, requestFd, ism2m, configureStatus);
      if (status != NSCam::toLiteral(EPipeMgr::NO_ERROR)) {
        configureStatus.insert(std::make_pair(
            pipeline->getUid(), std::make_tuple(sensorId, -1, -EINVAL)));
        continue;
      }
    }

    enablePipeAmount++;
    configureStatus.insert(std::make_pair(
        pipeline->getUid(),
        std::make_tuple(sensorId, -1, NSCam::toLiteral(EPipeMgr::NO_ERROR))));
  }

  // TODO(MTK): post configure process
  if (enablePipeAmount == 0) {
    LOGE("no available pipeline to configure");
    configureStatus.insert(
        std::make_pair(0, std::make_tuple(NO_SENSOR, -1, -EINVAL)));
  }

  return configureStatus;
}

/**
 * ISensorPipeProvider
 */
/**
 * Create a sensor pipe by sensor id
 *
 * @param[in] sensorId: the sensor id to create pipe
 * @return the sensor pipe just created
 */
std::shared_ptr<ISensorPipe> PipeMgr::createSensorPipe(
    uint32_t sensorId, uint32_t pipelineSchema,
    [[maybe_unused]] int32_t openId) {
  LOGD("pipeline schema(0x%x)", pipelineSchema);

  std::lock_guard<std::mutex> _l(lock_);
  switch (pipelineSchema & PIPELINE_MASK) {
    case SENSOR_RAW_PIPELINE:
    case SENSOR_YUV_PIPELINE:
      return createSensorPipeLocked(sensorId);
      break;
    case EXT_ISP_RAW_PIPELINE:
    case EXT_ISP_YUV_PIPELINE:
      return createSensorExternalIspPipeLocked(sensorId);
      break;
    default:
      CAM_ULOGM_ASSERT(false, "unsupported pipeline schema(0x%x)",
        pipelineSchema);
      return std::shared_ptr<ISensorPipe>();
  }
}

std::shared_ptr<ISensorPipe> PipeMgr::createSensorPipeLocked(
    uint32_t sensorId,
    SensorPipe::SensorToSensorInterfacePair* sensorToSeninf) {
  // return the allocated SensorPipe instance
  auto search = sensorPipes_.find(isp7::SensorId(sensorId));
  if (search != sensorPipes_.end()) {
    LOGD("find existing SensorPipe with sensorId(%u)", sensorId);
    return search->second;
  }

  CAM_ULOGM_ASSERT(sensorToSeninf,
                   "invalid sensorToSeninf by sensorId(%u), please check it",
                   sensorId);

  // otherwise, create a new one (used by PipeMgr::init())
  auto[ it, success ] = sensorPipes_.try_emplace(
      isp7::SensorId(sensorId),
      std::move(std::make_shared<SensorPipe>(isp7::SensorId(sensorId),
                                             *sensorToSeninf, pipemgr_)));
  if (!success) {
    LOGW(
        "no insertion occurs since there is an already-existing "
        "sensorPipe with sensorId(%u)",
        sensorId);
  } else {
    LOGD("new SensorPipe with sensorId(%u)", sensorId);
  }

  LOGD("created SensorPipe amount(%zu)", sensorPipes_.size());

  return it->second;
}

std::shared_ptr<ISensorPipe> PipeMgr::createSensorExternalIspPipeLocked(
    uint32_t sensorId,
    SensorPipe::SensorToSensorInterfacePair* sensorToSeninf) {
  // return the allocated SensorPipe instance
  auto search = sensorExternalIspPipes_.find(isp7::SensorId(sensorId));
  if (search != sensorExternalIspPipes_.end()) {
    LOGD("find existing SensorExternalIspPipe with sensorId(%u)", sensorId);
    return search->second;
  }

  CAM_ULOGM_ASSERT(sensorToSeninf,
                   "invalid sensorToSeninf by sensorId(%u), please check it",
                   sensorId);

  // otherwise, create a new one (used by PipeMgr::init())
  auto[it, success] =
      sensorExternalIspPipes_.try_emplace(isp7::SensorId(sensorId),
                               std::move(
                                 std::make_shared<SensorExternalIspPipe>(
                                   isp7::SensorId(sensorId),
                                   *sensorToSeninf,
                                   pipemgr_)));
  if (!success) {
    LOGW(
        "no insertion occurs since there is an already-existing "
        "sensorExternalIspPipe with sensorId(%u)",
        sensorId);
  } else {
    LOGD("new SensorExternalIspPipe with sensorId(%u)", sensorId);
  }

  LOGD("created SensorExternalIspPipe amount(%zu)",
    sensorExternalIspPipes_.size());

  return it->second;
}

/**
 * Destroy a sensor pipe by id
 *
 * @param[in] sensorId: the sensor id of the sensor pipe
 */
void PipeMgr::destroySensorPipe(uint32_t sensorId, uint32_t pipelineSchema) {
  std::lock_guard<std::mutex> _l(lock_);

  // destroy sensorpipe according to schema
  auto schema = pipelineSchema & PIPELINE_MASK;
  const bool isFromSensor = ((schema == SENSOR_RAW_PIPELINE) ||
                             (schema == SENSOR_YUV_PIPELINE));
  size_t remainingAmount = 0;

  if (isFromSensor) {
    auto search = sensorPipes_.find(isp7::SensorId(sensorId));
    if (search == sensorPipes_.end()) {
      LOGW("do nothing since there is no SensorPipe with sensorId(%u)",
        sensorId);
      return;
    }

    // Because of the complexity of SensorPipe instance,
    // such as its internal threads, we adopt recreation
    // instead of resetting its data member one by one with
    // the risk of the cumbersome thread lifecycle control.
    auto& sensorPipe(search->second);
    sensorPipe.reset(new SensorPipe(std::move(*sensorPipe)));

    remainingAmount = sensorPipes_.size();
  } else {
    auto search = sensorExternalIspPipes_.find(isp7::SensorId(sensorId));
    if (search == sensorExternalIspPipes_.end()) {
      LOGW("do nothing since there is no SensorExternalIspPipe "
           "with sensorId(%u)",
        sensorId);
      return;
    }

    // Because of the complexity of SensorPipe instance,
    // such as its internal threads, we adopt recreation
    // instead of resetting its data member one by one with
    // the risk of the cumbersome thread lifecycle control.
    auto& sensorPipe(search->second);
    sensorPipe.reset(new SensorExternalIspPipe(std::move(*sensorPipe)));

    remainingAmount = sensorExternalIspPipes_.size();
  }

  LOGD("remaining %s amount(%zu) pipelineSchema(0x%x)",
    isFromSensor ? "SensorPipe" : "SensorExternalIspPipe",
    remainingAmount,
    pipelineSchema);
}

/**
 * IRawPipeProvider
 */
/**
 * Create a raw pipe by raw pipe id
 *
 * @param[in] rawPipeId: the id to create raw pipe
 * @return the raw pipe just created
 */
std::shared_ptr<IRawPipe> PipeMgr::createRawPipe(uint32_t const& rawPipeId) {
  CAM_TRACE_CALL();

  std::lock_guard<std::mutex> _l(lock_);
  return createRawPipeLocked(rawPipeId);
}

std::shared_ptr<IRawPipe> PipeMgr::createRawPipeLocked(
    uint32_t const& rawPipeId) {
  CAM_TRACE_CALL();

  // return allocated RawPipe instance
  auto search = rawPipes_.find(rawPipeId);
  if (search != rawPipes_.end()) {
    LOGD("find existing RawPipe with Id(%u)", rawPipeId);
    return search->second;
  }

  auto raw_num = queryMaxRawNum();
  if (rawPipeId > (raw_num - 1)) {
    LOGE("invalid RawPipe Id(%d)", rawPipeId);
    return nullptr;
  }

  auto[ it, success ] = rawPipes_.try_emplace(
      rawPipeId, std::move(std::make_shared<RawPipe>(rawPipeId, pipemgr_)));
  if (!success) {
    LOGW(
        "no insertion occurs since there is an already-existing "
        "rawPipe with rawId(%u)",
        rawPipeId);
  } else {
    LOGD("new RawPipe with Id(%u)", rawPipeId);
  }

  LOGD("created RawPipe amount(%zu)", rawPipes_.size());

  return it->second;
}

/**
 * Destroy a raw pipe by id
 *
 * @param[in] rawPipeId: the sensor id of the sensor pipe
 */
void PipeMgr::destroyRawPipe(uint32_t const& rawPipeId) {
  std::lock_guard<std::mutex> _l(lock_);

  auto search = rawPipes_.find(rawPipeId);
  if (search == rawPipes_.end()) {
    LOGW("do nothing since there is no RawPipe with Id(%u)", rawPipeId);
    return;
  }

  // Because of the complexity of RawPipe instance,
  // such as its internal threads, we adopt recreation
  // instead of resetting its data member one by one with
  // the risk of the cumbersome thread lifecycle control.
  auto& rawPipe(search->second);
  LOGV("[old] sensorId(%d)", rawPipe->getId());

  rawPipe.reset(new RawPipe(std::move(*rawPipe)));
  LOGV("[new] sensorId(%d)", rawPipe->getId());

  LOGD("remaining RawPipe amount(%zu)", rawPipes_.size());
}

/**
 * ICamsysDeploymentBuilder
 */
/**
 * Create a camsys deployment and all pissible pipeline deployment
 *
 * @return the camsys deployment newly created
 */
std::shared_ptr<ICamsysDeployment> PipeMgr::createCamsysDeployment() {
  std::lock_guard<std::mutex> _l(lock_);

  LOGV("%s", __FUNCTION__);

  auto raw_num = queryMaxRawNum();
  uint32_t maxPipelineNum =
      numSupportSensor*(CHANNEL_ID_MAX - 1) + raw_num;
  std::shared_ptr<ICamsysDeployment> camDeploy =
      std::shared_ptr<CamsysDeployment>(
          new CamsysDeployment(numSupportSensor, maxPipelineNum));
  uint32_t uid = 0;
  std::string createName = "createCamsysDeployment size(";

  createName = createName +
          std::to_string(maxPipelineNum) + ") sensorId(";

  for (int i = 0; i < numSupportSensor * (CHANNEL_ID_MAX - 1); i++) {
    std::shared_ptr<IPipelineDeployment> pipeDeploy =
        createPipelineDeployment();

    uid++;
    pipeDeploy->dyna_cast()->setUid(uid);
    addPipeline(camDeploy, pipeDeploy);

    createName = createName + std::to_string(pipeDeploy->getSensorId());
    createName = createName + "/";
  }
  createName = createName + ") m2mId(";

  for (int i = 0; i < raw_num; i++) {
    std::shared_ptr<IPipelineDeployment> pipeDeploy =
        createPipelineDeployment();

    uid++;
    pipeDeploy->dyna_cast()->setUid(uid);
    pipeDeploy->dyna_cast()->setM2mId(i);
    addPipeline(camDeploy, pipeDeploy);

    createName = createName + std::to_string(pipeDeploy->getM2mId());
    createName = createName + "/";
  }
  createName = createName + ")";
  LOGD("%s", createName.c_str());

  return std::static_pointer_cast<ICamsysDeployment>(camDeploy);
}

/**
 * Create a pipeline deployment
 *
 * @return the pipeline deployment newly created
 */
std::shared_ptr<IPipelineDeployment> PipeMgr::createPipelineDeployment() {
  LOGV("%s", __FUNCTION__);

  return std::make_shared<PipelineDeployment>();
}

/**
 * Add a pipeline to the camsys deployment
 *
 * @param[in] camsysdeploy: the pipeline deployment to add into
 * @param[in] pipeline: the pipeline deployment to add
 */
void PipeMgr::addPipeline(
    std::shared_ptr<ICamsysDeployment>& camsysdeploy,
    std::shared_ptr<IPipelineDeployment> const& pipeline) {
  std::lock_guard<std::mutex> _l(pipeLock_);

  std::shared_ptr<CamsysDeployment> camDeploy = camsysdeploy->dyna_cast();

  camDeploy->addPipeline(pipeline->dyna_cast());

  LOGV("pipeline size(%zu) sensorId(%d) channelId(%d)",
       camDeploy->getPipelines().size(), pipeline->getSensorId(),
       pipeline->getChannelId());
}

/**
 * Retrieve a pipeline from current configured deployment by sensor id
 *
 * @param[in] sensorId: the pipeline id to retrieve from
 * @return the pipeline deployment
 */
std::shared_ptr<IPipelineDeployment> PipeMgr::getPipeline(uint32_t sensorId,
                                                          ChannelId channelId) {
  std::lock_guard<std::mutex> _l(pipeLock_);

  LOGV("%s", __FUNCTION__);

  if (camsysDeploy_ == nullptr)
    return nullptr;

  return camsysDeploy_->getPipeline(sensorId, channelId);
}

/**
 * Retrieve a pipeline from current configured deployment by RawPipe id
 *
 * @param[in] rawPipeId: the RawPipe pipeline id to retrieve from
 * @return the pipeline deployment
 */
std::shared_ptr<IPipelineDeployment> PipeMgr::getM2mPipeline(
                                                          uint32_t rawPipeId) {
  std::lock_guard<std::mutex> _l(pipeLock_);

  LOGV("%s", __FUNCTION__);

  if (camsysDeploy_ == nullptr)
    return nullptr;

  return camsysDeploy_->getM2mPipeline(rawPipeId);
}

/**
 * Query batch buffer amount of a pipiline by sensor
 *
 * @param[in] sensorId: the pipeline id to retrieve from
 * @return batch buffer amount
 */
uint32_t PipeMgr::getBatchBufferAmount(uint32_t sensorId, ChannelId channelId) {
  uint32_t batchAmount = 0;

  for (const auto& [_, batchNums] : batchBufferAmount_) {
    if (sensorId == _) {
        for (const auto& [_, batchNum] : batchNums) {
          if (channelId == _)
            batchAmount = batchNum;
        }
    }
  }

  return batchAmount;
}

/**
 * IPipeCapability
 */
/**
 * Convert V4L2 pixel format to image format
 *
 * @param[in] pixelFormat: V4L2 pixel format
 * @return image format
 */
uint32_t PipeMgr::getImageFormat(uint32_t pixelFormat) {
  uint32_t imageFormat = 0;

  for (int i = 0; i < ARRAY_SIZE(kFormatMapper); i++) {
    if (pixelFormat == kFormatMapper[i].pixelCode) {
      imageFormat = kFormatMapper[i].imageFormat;
      break;
    }
  }

  return imageFormat;
}

/**
 * Convert image format to V4L2 pixel format
 *
 * @param[in] imageFormat: image format
 * @return V4L2 pixel format
 */
uint32_t PipeMgr::getPixelFormat(uint32_t imageFormat) {
  uint32_t pixelFormat = eImgFmt_UNKNOWN;

  for (int i = 0; i < ARRAY_SIZE(kFormatMapper); i++) {
    if (imageFormat == kFormatMapper[i].imageFormat) {
      pixelFormat = kFormatMapper[i].pixelCode;
      LOGV("Image format (0x%x->%s)", imageFormat,
           kFormatMapper[i].fullName.c_str());
      break;
    }
  }

  return pixelFormat;
}

/**
 * Create CamsysTopology instance from SensorPipe and PipeStream
 *
 * @param[in] sensorPipe: the SensorPipe instance that
 * binds to a PipeStream instance.
 * @param[in] pipeStream: the PipeStream instance bound with
 * a SensorPipe instance.
 * @return a CamsysTopology instance representing the topology between
 * SensorPipe and PipeStream.
 */
CamsysTopology PipeMgr::buildCamsysTopology(const SensorPipe& sensorPipe,
                                            const PipeStream& pipeStream,
                                            const ChannelId& channelId) {
  const auto engineType(pipeStream.getEngineType());

  CAM_ULOGM_ASSERT(engineType == EngineType::RAW ||
                       engineType == EngineType::CAMSV ||
                       engineType == EngineType::MRAW,
                   "unsupported engineType(%s), please check it",
                   StringProvider::toString(engineType).c_str());

  if (engineType == EngineType::RAW)
    return {sensorPipe.getSensor()->getName(),
            sensorPipe.getSensorInterface()->getName(),
            MediaEngine::RAW,
            (uint32_t)channelId,
            {
                // engine: raw
                pipeStream.getEngine()->getName(),
                // stream: raw [2] input
                pipeStream.getStream(NODE_ID_RAWI_2)->getName(),
                // stream: raw output
                pipeStream.getStream(NODE_ID_MAIN_STREAM)->getName(),
                // stream: tuing input
                pipeStream.getStream(NODE_ID_META_STATS_CFG)->getName(),
                // stream: tuing [0-2] output
                pipeStream.getStream(NODE_ID_META_STATS_0)->getName(),
                pipeStream.getStream(NODE_ID_META_STATS_1)->getName(),
                pipeStream.getStream(NODE_ID_META_STATS_2)->getName(),
                // stream: external meta [0-2] output
                pipeStream.getStream(NODE_ID_EXTMETA_STATS_0)->getName(),
                pipeStream.getStream(NODE_ID_EXTMETA_STATS_1)->getName(),
                pipeStream.getStream(NODE_ID_EXTMETA_STATS_2)->getName(),
                // stream: yuv [1-5] output
                pipeStream.getStream(NODE_ID_YUVO_1)->getName(),
                pipeStream.getStream(NODE_ID_YUVO_2)->getName(),
                pipeStream.getStream(NODE_ID_YUVO_3)->getName(),
                pipeStream.getStream(NODE_ID_YUVO_4)->getName(),
                pipeStream.getStream(NODE_ID_YUVO_5)->getName(),
                // stream: drzs4n [1-3] output
                pipeStream.getStream(NODE_ID_DRZS4NO_1)->getName(),
                pipeStream.getStream(NODE_ID_DRZS4NO_2)->getName(),
                pipeStream.getStream(NODE_ID_DRZS4NO_3)->getName(),
                // stream: rzh1n2t [1-3] output
                pipeStream.getStream(NODE_ID_RZH1N2TO_1)->getName(),
                pipeStream.getStream(NODE_ID_RZH1N2TO_2)->getName(),
                pipeStream.getStream(NODE_ID_RZH1N2TO_3)->getName(),
                // stream: rzh1n2t [1-3] output
                pipeStream.getStream(NODE_ID_SVIMGO_1)->getName(),
                pipeStream.getStream(NODE_ID_SVIMGO_2)->getName(),
            }};

  if (engineType == EngineType::CAMSV)
    return {sensorPipe.getSensor()->getName(),
            sensorPipe.getSensorInterface()->getName(),
            MediaEngine::CAMSV,
            (uint32_t)channelId,
            {
                // engine: camsv
                pipeStream.getEngine()->getName(),
                // stream: camsv output
                pipeStream.getStream(NODE_ID_SV_MAIN_STREAM)->getName(),
            }};

  if (engineType == EngineType::MRAW) {
    return {sensorPipe.getSensor()->getName(),
            sensorPipe.getSensorInterface()->getName(),
            MediaEngine::MRAW,
            (uint32_t)channelId,
            {
                // engine: mraw
                pipeStream.getEngine()->getName(),
                // stream: mraw meta in
                pipeStream.getStream(NODE_ID_MRAW_META_STATS_CFG)->getName(),
                // stream: mraw meta out
                pipeStream.getStream(NODE_ID_MRAW_META_STATS_0)->getName(),
            }};
  }

  return {};
}

/**
 * Query specific DMA node support formats
 *
 * @param[in] nodeId: DMA node
 * @return supported format list
 */
std::vector<uint32_t> PipeMgr::queryFormat(NodeId nodeId) {
  CAM_TRACE_CALL();

  std::vector<uint32_t> imageFormat;
  struct v4l2_fmtdesc fmtdesc;
  std::shared_ptr<V4L2VideoNode> videoNode;
  struct media_entity_desc entityDesc;
  std::string entityName;
  int32_t status = NSCam::toLiteral(EPipeMgr::NO_ERROR);
  int i;

  // query node
  CLEAR(fmtdesc);

  const auto pipeStream = find(PipeStream::toEngineType(nodeId));
  if (!pipeStream) {
    LOGE("invalid PipeStream with nodeId(%d)", nodeId);
    return std::vector<uint32_t>();
  }

  auto videoEntity = pipeStream->getStream(nodeId);
  fmtdesc.type = [nodeId]() {
    switch (nodeId) {
      // multi-planar video output stream
      case NODE_ID_RAWI_2:
        return V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE;
      // multi-planar video capture stream
      case NODE_ID_MAIN_STREAM:
      case NODE_ID_YUVO_1:
      case NODE_ID_YUVO_2:
      case NODE_ID_YUVO_3:
      case NODE_ID_YUVO_4:
      case NODE_ID_YUVO_5:
      case NODE_ID_DRZS4NO_1:
      case NODE_ID_DRZS4NO_2:
      case NODE_ID_DRZS4NO_3:
      case NODE_ID_RZH1N2TO_1:
      case NODE_ID_RZH1N2TO_2:
      case NODE_ID_RZH1N2TO_3:
      case NODE_ID_SVIMGO_1:
      case NODE_ID_SVIMGO_2:
      case NODE_ID_SV_MAIN_STREAM:
        return V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
      default:
        CAM_ULOGM_ASSERT(false, "invalid nodeId(%d), please check it", nodeId);
        return V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
    }
  }();

  videoEntity->getDevice((std::shared_ptr<V4L2Device>&)videoNode);
  videoEntity->getEntityDesc(entityDesc);
  CAM_ULOGM_ASSERT(videoNode, "Get videoNode fail!");

  entityName = entityDesc.name;
  entityName = entityName + " :videoNode->QueryFormat";
  LOGV("==%s==", entityName.c_str());

  for (i = 0;; i++) {
    fmtdesc.index = i;
    status = videoNode->QueryFormat(&fmtdesc);
    if (status != NSCam::toLiteral(EPipeMgr::NO_ERROR))
      break;

    uint32_t imgFormat = getImageFormat(fmtdesc.pixelformat);
    if (imgFormat) {
      imageFormat.push_back(imgFormat);
      LOGV("pixelformat:0x%x, imageformat:0x%x", fmtdesc.pixelformat,
           imgFormat);
    }
  }

  if (i == 0) {
    LOGE("QueryFormat failed with nodeId(%s): %s",
         StringProvider::toString(nodeId).c_str(), strerror(-status));
  }

  return imageFormat;
}

/**
 * Query specific DMA node maximum output size
 *
 * @param[in] nodeId: DMA node
 * @param[in] imageFormat: specific image format to query
 * @return output size
 */
uint32_t PipeMgr::queryMaxWidth(NodeId nodeId, uint32_t imageFormat) {
  int32_t status = NSCam::toLiteral(EPipeMgr::NO_ERROR);
  struct v4l2_frmsizeenum frameSize;

  frameSize.index = 0;

  const auto pipeStream = find(PipeStream::toEngineType(nodeId));
  if (!pipeStream) {
    LOGE("invalid PipeStream with nodeId(%s)",
         StringProvider::toString(nodeId).c_str());
    return 0;
  }

  auto videoEntity = pipeStream->getStream(nodeId);

  // query node
  switch (nodeId) {
    case NODE_ID_MAIN_STREAM:
    case NODE_ID_RAWI_2:
    case NODE_ID_YUVO_1:
    case NODE_ID_YUVO_2:
    case NODE_ID_YUVO_3:
    case NODE_ID_YUVO_4:
    case NODE_ID_YUVO_5:
    case NODE_ID_DRZS4NO_1:
    case NODE_ID_DRZS4NO_2:
    case NODE_ID_DRZS4NO_3:
    case NODE_ID_SVIMGO_1:
    case NODE_ID_SVIMGO_2:
    case NODE_ID_RZH1N2TO_1:
    case NODE_ID_RZH1N2TO_2:
    case NODE_ID_RZH1N2TO_3: {
      frameSize.pixel_format = getPixelFormat(imageFormat);

      if (nodeId == NODE_ID_MAIN_STREAM || nodeId == NODE_ID_RAWI_2) {
        uint32_t bayerImageFormat = imageFormat << 2;
        frameSize.pixel_format = getPixelFormat(bayerImageFormat);
      }

      status = enumFrameSize(videoEntity, frameSize);
      if (status != NSCam::toLiteral(EPipeMgr::NO_ERROR))
        return 0;

      return frameSize.stepwise.max_width;
    }
    default:
      LOGW("unsupported node(%s)", StringProvider::toString(nodeId).c_str());
      return 0;
  }

  return 0;
}

/**
 * Query the maximum RAW resource number
 *
 * The maximum RAW resource number means how many RAW engines of the
 * current ISP generation.
 *
 * @return the maximum RAW resource number
 */
uint8_t PipeMgr::queryMaxRawNum() {
  const int32_t rawNum = NSCam::Utils::Properties::property_get_int32(
      "vendor.debug.camera.pipemgr.rawnum", 0);

  static_assert(
    MTK_CAM_UAPI_MAX_CORE_NUM <= std::numeric_limits<uint8_t>::max());
  CAM_ULOGM_ASSERT(
    rawNum <= std::numeric_limits<uint8_t>::max(), "rawNum(%d) out of range",
    rawNum);

  return LIKELY(rawNum == 0) ?
    static_cast<uint8_t>(MTK_CAM_UAPI_MAX_CORE_NUM) :
    static_cast<uint8_t>(rawNum);
}

/**
 * Query buffer depth
 *
 * This is for MW(middlware) buffer depth allocation reference.
 * The depth means how many buffer depth camsys can
 * run smoothly under 30fps.
 *
 * MW will also collect this from 3A module to make decision.
 *
 * @return buffer depth size
 */
uint32_t PipeMgr::queryBufferDepth() {
  return 4;
}

/**
 * Query PDE size
 *
* @param[out] pdeSize: max required memory size for pd
 */
void PipeMgr::queryPDESize(PDESize& pdeSize) {
  LOGW("no implementation in ISP7");
}

/**
 * Query statistic DMA format and buffer size
 *
 * @param[in] nodeId: statistic DMA node
 * @param[in] imageFormat: specific image format to query
 * @return meta format and buffer data size
 */
std::shared_ptr<MetaFormat> PipeMgr::queryMetaFormat(
  NodeId nodeId, uint32_t imageFormat) {
  auto metaFormat = std::make_shared<MetaFormat>();

  if (nodeId != NODE_ID_META_STATS_CFG && nodeId != NODE_ID_META_STATS_0 &&
      nodeId != NODE_ID_META_STATS_1 && nodeId != NODE_ID_META_STATS_2 &&
      nodeId != NODE_ID_MRAW_META_STATS_CFG &&
      nodeId != NODE_ID_MRAW_META_STATS_0 &&
      nodeId != NODE_ID_EXTMETA_STATS_0 && nodeId != NODE_ID_EXTMETA_STATS_1 &&
      nodeId != NODE_ID_EXTMETA_STATS_2) {
    LOGE("node(%d=%s) is not supported", nodeId,
      StringProvider::toString(nodeId).c_str());
    return nullptr;
  }

  int32_t status = NSCam::toLiteral(EPipeMgr::NO_ERROR);
  V4L2Format fmt;

  const auto pipeStream = find(PipeStream::toEngineType(nodeId));
  if (!pipeStream) {
    LOGE("invalid PipeStream with nodeId(%d)", nodeId);
    return 0;
  }

  auto videoEntity = pipeStream->getStream(nodeId);

  status = getFormat(videoEntity, fmt);
  if (status != NSCam::toLiteral(EPipeMgr::NO_ERROR)) {
    LOGE("query meta stats format error");
    metaFormat = nullptr;
  } else {
    struct v4l2_format* v4l2format = fmt.Get();
    metaFormat->dataformat = v4l2format->fmt.meta.dataformat;
    metaFormat->buffersize = v4l2format->fmt.meta.buffersize;

    LOGD("node(%s) dataFormat(%u) bufferSize(%u)",
      StringProvider::toString(nodeId).c_str(),
      metaFormat->dataformat, metaFormat->buffersize);
  }

  return metaFormat;
}

/**
 * Query RRZO scale up/down limitation
 *
 * @param[out] max ratio in percentage.
 * @param[out] min ratio in percentage.
 */
void PipeMgr::queryRrzRatioLimit(uint32_t& max, uint32_t& min) {
#define RRZO_RATIO_MAX 95
#define RRZO_RATIO_MIN 25
  max = RRZO_RATIO_MAX;
  min = RRZO_RATIO_MIN;
}

/**
 * Query FRZ scale up/down limitation
 *
 * @param[out] max ratio in percentage.
 * @param[out] min ratio in percentage.
 */
void PipeMgr::queryFrzRatioLimit(uint32_t& max, uint32_t& min) {
  max = FRZ_RATIO_MAX;
  min = FRZ_RATIO_MIN;
}

/**
 * Query whether the image format is a bayer type format
 *
 * @param[in] imageFormat: image format
 * @return true/false
 */
bool PipeMgr::isBayerFormat(uint32_t imageFormat) {
  bool isBayerFormat = true;

  switch (imageFormat) {
    case eImgFmt_BAYER8_BGGR:
    case eImgFmt_BAYER8_GBRG:
    case eImgFmt_BAYER8_GRBG:
    case eImgFmt_BAYER8_RGGB:
    case eImgFmt_BAYER10_BGGR:
    case eImgFmt_BAYER10_GBRG:
    case eImgFmt_BAYER10_GRBG:
    case eImgFmt_BAYER10_RGGB:
    case eImgFmt_BAYER12_BGGR:
    case eImgFmt_BAYER12_GBRG:
    case eImgFmt_BAYER12_GRBG:
    case eImgFmt_BAYER12_RGGB:
    case eImgFmt_BAYER14_BGGR:
    case eImgFmt_BAYER14_GBRG:
    case eImgFmt_BAYER14_GRBG:
    case eImgFmt_BAYER14_RGGB:
    case eImgFmt_BAYER10_BGGR_UNPAK:
    case eImgFmt_BAYER10_GBRG_UNPAK:
    case eImgFmt_BAYER10_GRBG_UNPAK:
    case eImgFmt_BAYER10_RGGB_UNPAK:
    case eImgFmt_BAYER12_BGGR_UNPAK:
    case eImgFmt_BAYER12_GBRG_UNPAK:
    case eImgFmt_BAYER12_GRBG_UNPAK:
    case eImgFmt_BAYER12_RGGB_UNPAK:
    case eImgFmt_BAYER14_BGGR_UNPAK:
    case eImgFmt_BAYER14_GBRG_UNPAK:
    case eImgFmt_BAYER14_GRBG_UNPAK:
    case eImgFmt_BAYER14_RGGB_UNPAK:
    case eImgFmt_BAYER16_BGGR_UNPAK:
    case eImgFmt_BAYER16_GBRG_UNPAK:
    case eImgFmt_BAYER16_GRBG_UNPAK:
    case eImgFmt_BAYER16_RGGB_UNPAK:
    case eImgFmt_FG_BAYER8_BGGR:
    case eImgFmt_FG_BAYER8_GBRG:
    case eImgFmt_FG_BAYER8_GRBG:
    case eImgFmt_FG_BAYER8_RGGB:
    case eImgFmt_FG_BAYER10_BGGR:
    case eImgFmt_FG_BAYER10_GBRG:
    case eImgFmt_FG_BAYER10_GRBG:
    case eImgFmt_FG_BAYER10_RGGB:
    case eImgFmt_FG_BAYER12_BGGR:
    case eImgFmt_FG_BAYER12_GBRG:
    case eImgFmt_FG_BAYER12_GRBG:
    case eImgFmt_FG_BAYER12_RGGB:
    case eImgFmt_FG_BAYER14_BGGR:
    case eImgFmt_FG_BAYER14_GBRG:
    case eImgFmt_FG_BAYER14_GRBG:
    case eImgFmt_FG_BAYER14_RGGB:
    case eImgFmt_BAYER10_MIPI_BGGR:
    case eImgFmt_BAYER10_MIPI_GBRG:
    case eImgFmt_BAYER10_MIPI_GRBG:
    case eImgFmt_BAYER10_MIPI_RGGB:
      isBayerFormat = true;
      break;
    default:
      isBayerFormat = false;
      break;
  }
  return isBayerFormat;
}

/**
 * Query supported sensor format
 *
 * @param[in] sensorId: the sensor to query for
 * @return supported format (mbus code, sensor mode also encoded) list
 */
std::vector<uint32_t> PipeMgr::querySensorFormat(uint32_t sensorId,
  uint32_t pipelineSchema) {
  unsigned int pad = 0;
  std::vector<uint32_t> formats;

  auto it = sensorModeStorage_.find(isp7::SensorId(sensorId));
  if (it != sensorModeStorage_.end()) {
    formats = it->second;
  } else {
    queryPadFormats(pad,
                    getSensorPipe(sensorId, pipelineSchema)->getSensor(),
                    formats);
    if (formats.size() > 0)
      sensorModeStorage_.insert(
          std::make_pair(isp7::SensorId(sensorId), formats));
  }

  for (uint32_t& format : formats)
    LOGV("query mbus format: 0x%x", format);

  return formats;
}

/**
 * Query the ext meta size
 *
 * @param[in] sensorId: the sensor to query for
 * @param[in] sensorScenario: supported sensor scenario
 * @return sensor's corresponding ext meta size of sensorScenario
 */
uint32_t PipeMgr::querySensorExtMetaSize(
  uint32_t sensorId,
  uint32_t sensorScenario,
  uint32_t pipelineSchema) {
  auto sensorPipe = getSensorPipe(sensorId, pipelineSchema);
  CAM_ULOGM_ASSERT(
    sensorPipe.get(), "invalid sensor pipe, please initialize it first");
  return sensorPipe->queryExtMetaSize(sensorScenario);
}

/**
 * Setter to store the time when last SOF event received
 *
 * @param[in] timestamp: the time when last SOF event coming
 */
void PipeMgr::setLastSofTime(uint64_t timestamp) {
  std::lock_guard<std::mutex> _l(lock_);
  lastSofTimeStamp_ = timestamp;
}

/**
 * Retrieve last SOF timestamp
 *
 * @return last SOF timestamp
 */
uint64_t PipeMgr::getLastSofTime() {
  std::lock_guard<std::mutex> _l(lock_);
  return lastSofTimeStamp_;
}

/**
 * Retrieve last RequestLicense
 *
 * @return last request fd being configured or just acquired
 */
int32_t PipeMgr::getLastRequestLicense() {
  std::lock_guard<std::mutex> _l(lock_);
  return lastReqLicenseFd_;
}

/**
 * try build m2m isp pipeline
 *
 * @param[in] pipeline: pipeline deployment with configuration param
 * @param[out] resultDeployment: CamsysDeployment try build result deployment
 * @param[out] resourceStatus: CamsysDeployment try build result feedback code
 * @param[out] buildStatus: try build status
 * @return status code
 */
int32_t PipeMgr::tryBuildPipeline(PipelineDeployment& m2mPipeline,
                                  ICamsysDeployment& resultDeployment,
                                  int32_t& resourceStatus,
                                  PipelineDeployStatus& buildStatus) {
  CAM_TRACE_NAME("tryBuildPipeline(M2M)");

  int32_t status = NSCam::toLiteral(EPipeMgr::NO_ERROR);

  const auto mid = m2mPipeline.getM2mId();

  // find() a pipestream for try build
  auto pipeStream = find(m2mPipeline.getEngineType());
  if (!pipeStream) {
    LOGE("cannot find PipeStream with M2mId(%u)", mid);
    buildStatus.insert(std::make_pair(m2mPipeline.getUid(),
                                      std::make_tuple(NO_SENSOR, -1, -EINVAL)));
    return NSCam::toLiteral(EPipeMgr::ERROR);
  }

  // single stream case
  std::stringstream debugMsg;

  debugMsg << "build m2mPipeline: Id(" << mid << ") ";

  const EngineType engineType = m2mPipeline.getEngineType();
  const auto[ rawMinNum, rawMaxNum ] = m2mPipeline.getRawNum();
  const int binSwitch = m2mPipeline.getBinSwitch();
  const int frzRatio = m2mPipeline.getFrzRatio();
  const uint32_t fps = m2mPipeline.getM2mFps();
  const int pixelMode = m2mPipeline.getPixelMode();
  const ResourceStrategy resourceStrategy = m2mPipeline.getResourceStrategy();

  // prepare result deployment
  std::shared_ptr<IPipelineDeployment> resultPipelinedeploy =
      resultDeployment.getM2mPipeline(mid);
  resultPipelinedeploy->setM2mFps(fps);

  // pack frame interval (denominator and numerator)
  struct v4l2_subdev_frame_interval frameInterval {
    .pad = 0,
    .reserved[0] = V4L2_SUBDEV_FORMAT_TRY,
    .interval {
      .numerator = 1,
      .denominator = fps,
    }
  };

  status = setFrameInterval(pipeStream->getEngine(), frameInterval);
  if (status != NSCam::toLiteral(EPipeMgr::NO_ERROR)) {
    LOGE("setFrameInterval(%d) failed", status);
    buildStatus.insert(std::make_pair(m2mPipeline.getUid(),
                                      std::make_tuple(NO_SENSOR, mid, status)));
    return status;
  }

  debugMsg << "isM2M(1) ";

  int featureId = EFeatureId::NORMAL_FEATURE | EFeatureId::PURE_OFFLINE_M2M;
  const auto& sensorInfo = m2mPipeline.getSensorInfo();
  SensorInfo& resultInfo = resultPipelinedeploy->getSensorInfo();
  resultInfo = sensorInfo;

  // set format (engine) with RAWI format
  // NOTE: resource check happens in this step
  struct mtk_cam_resource camsysResource;
  auto& rawResource(camsysResource.raw_res);
  auto& streamInfo = m2mPipeline.getStreamInfo();
  struct v4l2_subdev_format format;
  format.which = V4L2_SUBDEV_FORMAT_TRY;
  for (const auto& info : streamInfo) {
    switch (info.nodeId) {
      case NODE_ID_RAWI_2:
        // since no sensor, use rawi2 for raw sink pad format
        format.pad = 0;
        format.format.width = info.size.w;
        format.format.height = info.size.h;
        // since no sensor involving, make it fixed to a common mbus code
        format.format.code = MEDIA_BUS_FMT_SBGGR10_1X10;
        format.format.field = V4L2_FIELD_NONE;
        format.format.colorspace = 0;
        status = setFormat(pipeStream->getEngine(), format);
        if (status != NSCam::toLiteral(EPipeMgr::NO_ERROR)) {
          LOGE("set format to engine(%s) failed, please check resource plan",
               pipeStream->getEngine()->getName());
          buildStatus.insert(std::make_pair(
              m2mPipeline.getUid(), std::make_tuple(NO_SENSOR, mid, status)));
          return status;
        }

        if (format.format.width != info.size.w) {
          LOGD("rawi size(%d,%d) => resource(%d,%d)", info.size.w, info.size.h,
               format.format.width, format.format.height);
          resultInfo.size.w = format.format.width;
          resultInfo.size.h = format.format.height;
          resourceStatus |= 1 << RESULT_ID_RESOURCE_CHANGE;
        }

        // pass source pad format to engine's sink pad format it bound to
        camsysResource.sink_fmt = &format.format;

        // initialize hardware engine resource configuration
        rawResource.feature = featureId;
        rawResource.strategy = resourceStrategy;
        rawResource.raw_max =
            rawMaxNum == 0 ? MTK_CAM_RESOURCE_DEFAULT : rawMaxNum;
        rawResource.raw_min =
            rawMinNum == 0 ? MTK_CAM_RESOURCE_DEFAULT : rawMinNum;
        rawResource.bin = binSwitch;
        rawResource.path_sel = MTK_CAM_RESOURCE_DEFAULT;
        rawResource.pixel_mode = pixelMode;
        rawResource.hw_mode = resultInfo.hwMode;

        LOGD(
            "[user setting] camsysResource feature(%" PRIx64 ") "
            "strategy(%u) rawNum(M/m/u:%u/%u/%u) bin(%u) pathSel(%u) "
            "pixelMode(%u) throughput(%llu)",
            static_cast<uint64_t>(rawResource.feature),
            rawResource.strategy, rawResource.raw_max, rawResource.raw_min,
            rawResource.raw_used, rawResource.bin, rawResource.path_sel,
            rawResource.pixel_mode, rawResource.throughput);

        struct v4l2_ext_control ext_ctrl {
          .id = V4L2_CID_MTK_CAM_RAW_RESOURCE_CALC,
          .size = sizeof(camsysResource),
          .ptr = &camsysResource
        };

        {
          CAM_TRACE_NAME("rawResourceCalc");
          // NOTE: resource calculation happens in this step
          status = tryControl(pipeStream->getEngine(), &ext_ctrl);
          if (status != NSCam::toLiteral(EPipeMgr::NO_ERROR)) {
            LOGE("tryControl(%s) failed",
                 StringProvider::toString(ext_ctrl.id).c_str());
            buildStatus.insert(std::make_pair(m2mPipeline.getUid(),
                                              std::make_tuple(NO_SENSOR, -1,
                                              status)));
            return status;
          }
        }

        LOGD(
            "[driver report] camsysResource feature(%" PRIx64 ") "
            "strategy(%u) rawNum(M/m/u:%u/%u/%u) bin(%u) pathSel(%u) "
            "pixelMode(%u) throughput(%llu)",
            static_cast<uint64_t>(rawResource.feature),
            rawResource.strategy, rawResource.raw_max, rawResource.raw_min,
            rawResource.raw_used, rawResource.bin, rawResource.path_sel,
            rawResource.pixel_mode, rawResource.throughput);

        // fill the number of RAW reousrce the driver needed
        resultPipelinedeploy->dyna_cast()->setRawUsedNum(rawResource.raw_used);
        // fill the pixel mode the driver needed
        resultPipelinedeploy->setPixelMode(PixelMode(rawResource.pixel_mode));

        break;
    }
  }

  LOGD("engine size(%d,%d) resourceStatus(%d) streamInfo size(%zu)",
       resultInfo.size.w, resultInfo.size.h, resourceStatus, streamInfo.size());

  // stream outputs
  std::vector<StreamInfo> resultStreamInfos;
  for (const auto& info : streamInfo) {
    StreamInfo resultNodeInfo;

    switch (info.nodeId) {
      case NODE_ID_MAIN_STREAM:
      case NODE_ID_RAWI_2:
      case NODE_ID_YUVO_1:
      case NODE_ID_YUVO_2:
      case NODE_ID_YUVO_3:
      case NODE_ID_YUVO_4:
      case NODE_ID_YUVO_5:
      case NODE_ID_DRZS4NO_1:
      case NODE_ID_DRZS4NO_2:
      case NODE_ID_DRZS4NO_3:
      case NODE_ID_RZH1N2TO_1:
      case NODE_ID_RZH1N2TO_2:
      case NODE_ID_RZH1N2TO_3: {
        V4L2Format streamFormat;

        // source pad (stream hub)
        format.pad = getRawPad(info.nodeId);
        format.which = V4L2_SUBDEV_FORMAT_TRY;
        format.format.field = V4L2_FIELD_NONE;

        resultNodeInfo.nodeId = info.nodeId;
        resultNodeInfo.pool.bufNum = info.pool.bufNum;

        auto streamEntity = pipeStream->getStream(info.nodeId);
        if (!streamEntity) {
          buildStatus.insert(std::make_pair(
              m2mPipeline.getUid(), std::make_tuple(NO_SENSOR, mid, -EINVAL)));
          return NSCam::toLiteral(EPipeMgr::ERROR);
        }

        status = setFormat(pipeStream->getEngine(), format);
        if (status != NSCam::toLiteral(EPipeMgr::NO_ERROR)) {
          buildStatus.insert(std::make_pair(
              m2mPipeline.getUid(), std::make_tuple(NO_SENSOR, mid, status)));
          continue;
        }

        // sink pad (node)
        // query capability
        queryCapability(streamEntity);
        // query format
        queryFormat(info.nodeId);

        // config format
        streamFormat.SetType(getBufType(streamEntity));
        streamFormat.SetWidth(info.size.w);
        streamFormat.SetHeight(info.size.h);
        streamFormat.SetBytesPerLine(info.stride, 0);
        streamFormat.SetSizeImage(info.size.w * info.size.h, 0);

        uint32_t pixelFormat = getPixelFormat(info.imageFormat);

        if (pixelFormat)
          streamFormat.SetPixelFormat(pixelFormat);

        status = tryFormat(streamEntity, streamFormat);
        if (status != NSCam::toLiteral(EPipeMgr::NO_ERROR)) {
          buildStatus.insert(std::make_pair(
              m2mPipeline.getUid(), std::make_tuple(NO_SENSOR, mid, status)));
          continue;
        }
        resultNodeInfo.size.w = streamFormat.Width();
        resultNodeInfo.size.h = streamFormat.Height();

        // TODO(MTK): support multiplane
        resultNodeInfo.stride = streamFormat.BytesPerLine(0);
        resultNodeInfo.sizeImage = streamFormat.SizeImage(0);

        resultNodeInfo.imageFormat = info.imageFormat;
        resultNodeInfo.rawFormat = info.rawFormat;
        resultNodeInfo.ratio = 0;
        resultNodeInfo.validFrame = 0;
        resultStreamInfos.push_back(resultNodeInfo);
        resultPipelinedeploy->setStream(resultStreamInfos);

        if (resultNodeInfo.size.w != info.size.w ||
            resultNodeInfo.size.h != info.size.h ||
            resultNodeInfo.stride != info.stride)
          resourceStatus |= 1 << RESULT_ID_NODE_FORMAT_CHANGE;

        LOGD(
            "node(%s) size(%d,%d) stride(%d) sizeImage(%d) "
            "status(%d)",
            StringProvider::toString(info.nodeId).c_str(),
            resultNodeInfo.size.w, resultNodeInfo.size.h, resultNodeInfo.stride,
            resultNodeInfo.sizeImage, resourceStatus);
        break;
      }
      case NODE_ID_SV_MAIN_STREAM: {
        V4L2Format streamFormat;

        format.pad = 1;
        format.which = V4L2_SUBDEV_FORMAT_TRY;
        format.format.width = info.size.w;
        format.format.height = info.size.h;
        format.format.field = V4L2_FIELD_NONE;

        resultNodeInfo.nodeId = info.nodeId;

        auto streamEntity = pipeStream->getStream(info.nodeId);
        if (!streamEntity) {
          buildStatus.insert(std::make_pair(
              m2mPipeline.getUid(), std::make_tuple(NO_SENSOR, mid, -EINVAL)));
          return NSCam::toLiteral(EPipeMgr::ERROR);
        }

        status = setFormat(pipeStream->getEngine(), format);
        if (status != NSCam::toLiteral(EPipeMgr::NO_ERROR)) {
          buildStatus.insert(std::make_pair(
              m2mPipeline.getUid(), std::make_tuple(NO_SENSOR, mid, status)));
          continue;
        }

        // config format
        streamFormat.SetType(getBufType(streamEntity));
        streamFormat.SetWidth(info.size.w);
        streamFormat.SetHeight(info.size.h);
        streamFormat.SetBytesPerLine(info.stride, 0);
        streamFormat.SetSizeImage(info.size.w * info.size.h, 0);

        uint32_t pixelFormat = getPixelFormat(info.imageFormat);

        if (pixelFormat)
          streamFormat.SetPixelFormat(pixelFormat);

        status = tryFormat(streamEntity, streamFormat);
        if (status != NSCam::toLiteral(EPipeMgr::NO_ERROR)) {
          buildStatus.insert(std::make_pair(
              m2mPipeline.getUid(), std::make_tuple(NO_SENSOR, mid, status)));
          continue;
        }
        resultNodeInfo.size.w = streamFormat.Width();
        resultNodeInfo.size.h = streamFormat.Height();

        resultNodeInfo.stride = streamFormat.BytesPerLine(0);
        resultNodeInfo.sizeImage = streamFormat.SizeImage(0);
        resultNodeInfo.imageFormat = info.imageFormat;
        resultNodeInfo.rawFormat = info.rawFormat;
        resultNodeInfo.ratio = 0;
        resultNodeInfo.validFrame = 0;
        resultStreamInfos.push_back(resultNodeInfo);
        resultPipelinedeploy->setStream(resultStreamInfos);

        if (resultNodeInfo.size.w != info.size.w ||
            resultNodeInfo.size.h != info.size.h ||
            resultNodeInfo.stride != info.stride)
          resourceStatus |= 1 << RESULT_ID_NODE_FORMAT_CHANGE;

        LOGD(
            "node(%s) size(%d,%d) stride(%d) sizeImage(%d) "
            "status(%d)",
            StringProvider::toString(info.nodeId).c_str(),
            resultNodeInfo.size.w, resultNodeInfo.size.h, resultNodeInfo.stride,
            resultNodeInfo.sizeImage, resourceStatus);
        break;
      }
      default: {
        LOGW("Node(%s) is not supported",
             StringProvider::toString(info.nodeId).c_str());
        break;
      }
    }
  }

  LOGD("%s status(%d)", debugMsg.str().c_str(), resourceStatus);
  return status;
}

/**
 * Config m2m isp pipeline
 *
 * @param[in] m2mPipeline: m2m pipeline deployment with configuration param
 * @param[in] requestFd: to align with specific frame request
 * @param[out] configureStatus: CamsysDeployment config result feedback code
 * @return status code
 */
int32_t PipeMgr::configPipeline(std::shared_ptr<PipelineDeployment> m2mPipeline,
                                int32_t requestFd,
                                PipelineDeployStatus& configureStatus) {
  CAM_TRACE_NAME("configPipeline(M2M)");

  int32_t status = NSCam::toLiteral(EPipeMgr::NO_ERROR);

  if (m2mPipeline->getStreamInfo().size() <= 0)
    return status;

  const auto mid = m2mPipeline->getM2mId();
  auto& sensorInfo = m2mPipeline->getSourceSensorInfo();
  auto rawPipe = rawPipes_.at(mid);
  const EngineType engineType = m2mPipeline->getEngineType();
  const auto[rawMinNum, rawMaxNum] = m2mPipeline->getRawNum();
  const int binSwitch = m2mPipeline->getBinSwitch();
  const int frzRatio = m2mPipeline->getFrzRatio();
  const uint32_t fps = m2mPipeline->getM2mFps();
  const PixelMode pixelMode = m2mPipeline->getPixelMode();
  const ResourceStrategy resourceStrategy = m2mPipeline->getResourceStrategy();
  auto pdeInfo = m2mPipeline->getPDEUsage();
  int nodeCount = 0;

  // choose a spare PipeStream that has a Camsys pipeline set internally.
  // if a spare PipeStream exists, pairs it with the respective SensorPipe
  // that maps to a sensor-to-seninf pair, accordingly.

  // 3. bind a pipestream for the one willing to use
  auto pipeStream = bind(mid, engineType);
  if (!pipeStream) {
    LOGE("bind RawPipe(%d) to PipeStream failed", mid);
    configureStatus.insert(std::make_pair(m2mPipeline->getUid(),
                                      std::make_tuple(NO_SENSOR, mid, status)));

    return status;
  }

  // NOTE: force request fd to -1 if not streaming on
  if (!pipeStream->isActive()) {
    LOGW("pipeStream(%s) is not active, force request fd to -1",
      pipeStream->getEngine()->getName());
    requestFd = -1;
  }

  // set bound PipeStream to RawPipe
  rawPipe->setBoundPipeStream(pipeStream);

  // pack frame interval (denominator and numerator)
  struct v4l2_subdev_frame_interval frameInterval {
    .pad = 0,
    .reserved[0] = V4L2_SUBDEV_FORMAT_ACTIVE,
    .interval {
      .numerator = 1,
      .denominator = fps,
    }
  };

  const auto engine = pipeStream->getEngine();

  status = setFrameInterval(engine, frameInterval);
  if (status != NSCam::toLiteral(EPipeMgr::NO_ERROR)) {
    LOGE("setFrameInterval(%d) failed", status);
    configureStatus.insert(std::make_pair(m2mPipeline->getUid(),
                        std::make_tuple(NO_SENSOR, mid, status)));
    return status;
  }

  // TODO(rawpipe): keep global featureid for rawpipe
  int featureId = EFeatureId::NORMAL_FEATURE | EFeatureId::PURE_OFFLINE_M2M;

  // not raw switch, update pipestream feature right away
  if (pipeStream->getEngineType() == EngineType::RAW) {
    if (!pipeStream->isSwitching()) {
        if (pipeStream->isIdle()) {
          pipeStream->featureChanging(true);
          pipemgr_->pipeStreamFeatureId_[pipeStream->getEngineId()] =
              featureId;
        }
    } else if (pipeStream->isSwitching()) {
        pipemgr_->pipeStreamFeatureId_[pipeStream->getEngineId()] =
            featureId;
        pipeStream->featureChangeRequest(requestFd);
        LOGD("raw feature will change on requestFd(%d)", requestFd);
    }
  }

  auto& streamInfo = m2mPipeline->getStreamInfo();
  struct v4l2_subdev_format format;
  format.which = V4L2_SUBDEV_FORMAT_ACTIVE;
  for (const auto& info : streamInfo) {
    switch (info.nodeId) {
      case NODE_ID_RAWI_2:
        // since no sensor, use rawi2 for raw sink pad format
        format.pad = 0;
        format.format.width = info.size.w;
        format.format.height = info.size.h;
        format.format.field = V4L2_FIELD_NONE;
        if (sensorInfo.sensorScenario != SENSOR_SCENARIO_ID_NONE &&
            sensorInfo.id != NO_SENSOR) {
          format.format.code = getSensorMbusCode(sensorInfo.sensorScenario,
                                   sensorInfo.id);
        } else {
          format.format.code = MEDIA_BUS_FMT_SBGGR10_1X10;
          LOGW("no source sensor info in pure m2m pipeline");
        }
        format.format.colorspace = 0;
        status = setFormat(pipeStream->getEngine(), format);
        if (status != NSCam::toLiteral(EPipeMgr::NO_ERROR)) {
          LOGE("set format to engine(%s) failed, please check resource plan",
               pipeStream->getEngine()->getName());
          configureStatus.insert(std::make_pair(m2mPipeline->getUid(),
                        std::make_tuple(NO_SENSOR, mid, status)));
          return status;
        }

        if (format.format.width != info.size.w)
          LOGD("rawi size(%d,%d) => resource(%d,%d)", info.size.w, info.size.h,
               format.format.width, format.format.height);

        // resource strategy configuration control
        struct mtk_cam_resource camsysResource;
        auto& rawResource(camsysResource.raw_res);

        // pass source pad format to engine's sink pad format it bound to
        camsysResource.sink_fmt = &format.format;

        // initialize hardware engine resource configuration
        rawResource.feature = featureId;
        rawResource.strategy = resourceStrategy;
        rawResource.raw_max =
            rawMaxNum == 0 ? MTK_CAM_RESOURCE_DEFAULT : rawMaxNum;
        rawResource.raw_min =
            rawMinNum == 0 ? MTK_CAM_RESOURCE_DEFAULT : rawMinNum;
        rawResource.bin = binSwitch;
        rawResource.path_sel = MTK_CAM_RESOURCE_DEFAULT;
        rawResource.pixel_mode = pixelMode;
        rawResource.hw_mode = sensorInfo.hwMode;

        LOGD(
            "[user setting] camsysResource feature(%" PRIx64 ") "
            "strategy(%u) rawNum(M/m/u:%u/%u/%u) bin(%u) pathSel(%u) "
            "pixelMode(%u) throughput(%llu) hwMode(%lld)",
            static_cast<uint64_t>(rawResource.feature),
            rawResource.strategy, rawResource.raw_max, rawResource.raw_min,
            rawResource.raw_used, rawResource.bin, rawResource.path_sel,
            rawResource.pixel_mode, rawResource.throughput,
            rawResource.hw_mode);

        struct v4l2_ext_control ext_ctrl {
          .id = V4L2_CID_MTK_CAM_RAW_RESOURCE_CALC,
          .size = sizeof(camsysResource),
          .ptr = &camsysResource
        };

        DLOGD("[BEFORE RAW_RESOURCE] wxh(%ux%u, 0x%08x) pad(%u) colorspace(%d)",
              format.format.width, format.format.height, format.format.code,
              format.pad, format.format.colorspace);

        {
          CAM_TRACE_NAME("rawResourceCalc");
          status = setControl(pipeStream->getEngine(), &ext_ctrl, requestFd);
          if (status != NSCam::toLiteral(EPipeMgr::NO_ERROR)) {
            LOGE("setControl(%s) failed",
                  StringProvider::toString(ext_ctrl.id).c_str());
            configureStatus.insert(std::make_pair(m2mPipeline->getUid(),
                                    std::make_tuple(NO_SENSOR, mid, status)));
            return status;
          }
        }

        DLOGD("[AFTER RAW_RESOURCE] wxh(%ux%u, 0x%08x) pad(%u) colorspace(%d)",
              format.format.width, format.format.height, format.format.code,
              format.pad, format.format.colorspace);

        LOGD(
            "[driver report] camsysResource feature(%u) "
            "strategy(%u) rawNum(M/m/u:%u/%u/%u) bin(%u) pathSel(%u) "
            "pixelMode(%u) throughput(%llu)",
            rawResource.feature,
            rawResource.strategy, rawResource.raw_max, rawResource.raw_min,
            rawResource.raw_used, rawResource.bin, rawResource.path_sel,
            rawResource.pixel_mode, rawResource.throughput);
        break;
    }
  }

  auto isPDEenabled = [&]() {
    if (pdeInfo.supported && engineType == EngineType::RAW &&
        max_pdo_size_ && max_pdi_size_)
      return true;
    return false;
  };

  // PDE: set the pde sensor max size to the kernel
  if (engineType == EngineType::RAW)
    configPDEInformation(pipeStream->getEngine(), pdeInfo);

  // update core input size
  NSCam::MSize coreInputSize;
  if (binSwitch == BIN_ON || binSwitch == CBN_2X2_ON) {
    coreInputSize.w = format.format.width >> 1;
    coreInputSize.h = format.format.height >> 1;
  } else if (binSwitch == CBN_3X3_ON) {
    coreInputSize.w = format.format.width / 3 & ~1;
    coreInputSize.h = format.format.height / 3 & ~1;
  } else if (binSwitch == CBN_4X4_ON) {
    coreInputSize.w = format.format.width >> 2;
    coreInputSize.h = format.format.height >> 2;
  } else {
    coreInputSize.w = format.format.width;
    coreInputSize.h = format.format.height;
  }
  // TODO(rawpipe): by m2m id
  // coreInputSizePool_[sensorId] = coreInputSize;
  // LOGD("update core input size: pool size(%zu)", coreInputSizePool_.size());

  // stream outputs
  int buf_state = 0;
  for (const auto& info : streamInfo) {
    auto bufferPool = pipeStream->getBufferPool(info.nodeId);

    CAM_ULOGM_ASSERT(bufferPool,
                     "[%s] invalid buffer pool of node(%s), please check it",
                     pipeStream->getEngine()->getName(),
                     StringProvider::toString(info.nodeId).c_str());

    // create stream info
    bufferPool->streamInfo = std::move(std::make_shared<StreamInfo>(info));

    LOGD("configure node(%s)", StringProvider::toString(info.nodeId).c_str());

    switch (info.nodeId) {
      // images
      case NODE_ID_MAIN_STREAM:
      case NODE_ID_RAWI_2:
      case NODE_ID_YUVO_1:
      case NODE_ID_YUVO_2:
      case NODE_ID_YUVO_3:
      case NODE_ID_YUVO_4:
      case NODE_ID_YUVO_5:
      case NODE_ID_DRZS4NO_1:
      case NODE_ID_DRZS4NO_2:
      case NODE_ID_DRZS4NO_3:
      case NODE_ID_RZH1N2TO_1:
      case NODE_ID_RZH1N2TO_2:
      case NODE_ID_RZH1N2TO_3: {
        nodeCount++;
        V4L2Format streamFormat;

        // source pad (output from stream hub)
        format.pad = getRawPad(info.nodeId);
        format.which = V4L2_SUBDEV_FORMAT_ACTIVE;
        format.format.width = info.size.w;
        format.format.height = info.size.h;
        format.format.field = V4L2_FIELD_NONE;

        auto streamEntity = pipeStream->getStream(info.nodeId);

        status = setFormat(engine, format);
        if (status != (int32_t)EPipeMgr::NO_ERROR) {
          configureStatus.insert(std::make_pair(m2mPipeline->getUid(),
                        std::make_tuple(NO_SENSOR, mid, status)));

          return status;
        }

        // sink pad (input of node)
        // query capability
        // queryCapability(streamEntity);
        // query format
        // queryFormat(info.nodeId);

        // config format
        streamFormat.SetType(getBufType(streamEntity));
        streamFormat.SetWidth(info.size.w);
        streamFormat.SetHeight(info.size.h);
        streamFormat.SetBytesPerLine(info.stride, 0);
        streamFormat.SetSizeImage(info.size.w * info.size.h, 0);
        if (requestFd >= 0)
          streamFormat.SetRequestFd(requestFd);

        uint32_t pixelFormat = getPixelFormat(info.imageFormat);

        if (pixelFormat)
          streamFormat.SetPixelFormat(pixelFormat);

        status = setFormat(streamEntity, streamFormat);
        if (status != (int32_t)EPipeMgr::NO_ERROR) {
          configureStatus.insert(std::make_pair(m2mPipeline->getUid(),
                        std::make_tuple(NO_SENSOR, mid, status)));

          return status;
        }
        // setup buffer
        if (info.pool.bufNum > 0) {
          // keep size image for buffer dump
          (*bufferPool.get()).streamInfo->sizeImage = streamFormat.SizeImage(0);
        }
        break;
      }
      // statistics
      case NODE_ID_META_STATS_CFG:
      case NODE_ID_META_STATS_0:
      case NODE_ID_META_STATS_1:
      case NODE_ID_META_STATS_2: {
        nodeCount++;
        if (info.pool.bufNum > 0) {
          if (mIsBufferDumpEnable && mIsDumpFolderExist) {
            std::shared_ptr<MetaFormat> metaCfgFmt =
                queryMetaFormat(info.nodeId);
            (*bufferPool.get()).streamInfo->sizeImage = metaCfgFmt->buffersize;
            // PDE: require both meta_cfg/meta_out0
            buf_state |= 1 << info.nodeId;
          }
        }
        break;
      }
      case NODE_ID_MRAW_META_STATS_CFG:
      case NODE_ID_MRAW_META_STATS_0: {
        nodeCount++;
        if (info.pool.bufNum > 0) {
          if (mIsBufferDumpEnable && mIsDumpFolderExist) {
            std::shared_ptr<MetaFormat> metaCfgFmt =
                queryMetaFormat(info.nodeId);
            (*bufferPool.get()).streamInfo->sizeImage = metaCfgFmt->buffersize;
          }
        }
        break;
      }
      default: {
        LOGD("Node(%s) is not supported",
             StringProvider::toString(info.nodeId).c_str());
        break;
      }
    }
  }

  // PDE: check while the pdeUsage ready only
  if (isPDEenabled())
    getPDEInformation(pipeStream->getEngine(), pdeInfo, buf_state);

  if (nodeCount == 0)
    LOGW("no stream node config for rawpipe:%d", mid);

  return status;
}

}  // namespace isp7
}  // namespace pipemgr
}  // namespace camsys
}  // namespace NSCam
