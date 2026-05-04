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

#define LOG_TAG "MtkCam/PipeStream"

#include <sys/mman.h>
#include <sys/resource.h>
#include <sys/syscall.h>

#include <video/mtk_camera-videodev2.h>
#include <video/mtk_camera-v4l2-controls.h>

#include <internal/mtkcam-core/hw/camsys/pipe_mgr/isp7s/PipeMgr.h>
#include <internal/mtkcam-core/hw/camsys/pipe_mgr/isp7s/PipeStream.h>
#include <internal/mtkcam-core/hw/camsys/pipe_mgr/isp7s/RequestLicenseMgr.h>
#include <internal/mtkcam-core/hw/camsys/pipe_mgr/isp7s/StringProvider.h>
#include <internal/mtkcam-core/hw/camsys/pipe_mgr/utils/Log.h>
#include <mtkcam-core/hw/camsys/pipe_mgr/isp7/IPipelineDeployment.h>
#include <mtkcam-core/utils/Compiler.h>
#include <mtkcam-interfaces/utils/std/Trace.h>
#include <mtkcam-interfaces/utils/std/TypeTraits.h>
#include <mtkcam-interfaces/perfCtrl/ICam3PerfCtrl.h>

#include <algorithm>
#include <csignal>
#include <memory>
#include <sstream>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

CAM_ULOG_DECLARE_MODULE_ID(MOD_PIPEMGR_BASIC)

namespace NSCam {
namespace camsys {
namespace pipemgr {
namespace isp7 {

std::string PipeStream::toString(PipeStream::State state) {
  switch (state) {
    case PipeStream::State::INIT:
      return "INIT";
    case PipeStream::State::IDLE:
      return "IDLE";
    case PipeStream::State::ACTIVE:
      return "ACTIVE";
    case PipeStream::State::SUSPEND:
      return "SUSPEND";
    default:
      return "unknown";
  }
}

PipeStream::PipeStream(const std::string& enginePrefix,
                       uint32_t engineId,
                       std::shared_ptr<PipeMgr> pipeMgr,
                       std::string* debugMsg)
    : enginePrefix_(enginePrefix),
      engineId_(engineId),
      pipemgr_(pipeMgr),
      engineName_(enginePrefix + std::to_string(engineId)),
      pipeStreamPrefix_(engineName_ + "."),
      engineEntityId_(toEngineEntityId(enginePrefix)),
      state_(PipeStream::State::INIT) {
  auto isSame = [](const std::string& lhs, const std::string& rhs) {
    return lhs.compare(rhs) == 0;
  };

  if (isSame(enginePrefix, pipemgr_->kDefs_.raw_prefix)) {
    engineType_ = EngineType::RAW;
  } else if (isSame(enginePrefix, pipemgr_->kDefs_.camsv_prefix)) {
    engineType_ = EngineType::CAMSV;
  } else if (isSame(enginePrefix, pipemgr_->kDefs_.mraw_prefix)) {
    engineType_ = EngineType::MRAW;
  } else {
    CAM_ULOGM_ASSERT(false, "enginePrefix(%s) is no supported, please check it",
                     enginePrefix.c_str());
  }

  std::stringstream __debugMsg;
  __debugMsg << "| engine(" << engineName_.c_str() << ") " <<
  "type(" << StringProvider::toString(engineType_).c_str() << ") " <<
  "id(" << engineId_ << ") ";

  if (debugMsg)
    debugMsg->append(__debugMsg.str());
  else
    LOGD("%s", __debugMsg.str().c_str());
}

PipeStream::~PipeStream() {
  LOGD("engine(%s) id(%u) released",
       StringProvider::toString(engineType_).c_str(), engineId_);
}

pipemgr::isp7::NodeId PipeStream::toNodeId(EntityId entityId) {
  switch (entityId) {
    case EntityId::RAW_INPUT_2:
      return isp7::NodeId::NODE_ID_RAWI_2;  // RAW input/output
    case EntityId::RAW_OUTPUT:
      return isp7::NodeId::NODE_ID_MAIN_STREAM;
    case EntityId::CAMSV_OUTPUT:
      return isp7::NodeId::NODE_ID_SV_MAIN_STREAM;
    case EntityId::META_INPUT:
      return isp7::NodeId::NODE_ID_META_STATS_CFG;  // meta input/output
    case EntityId::META_OUTPUT_0:
      return isp7::NodeId::NODE_ID_META_STATS_0;
    case EntityId::META_OUTPUT_1:
      return isp7::NodeId::NODE_ID_META_STATS_1;
    case EntityId::MRAW_META_INPUT:
      return isp7::NodeId::NODE_ID_MRAW_META_STATS_CFG;
    case EntityId::MRAW_META_OUTPUT_0:
      return isp7::NodeId::NODE_ID_MRAW_META_STATS_0;
    case EntityId::YUV_OUTPUT_1:
      return isp7::NodeId::NODE_ID_YUVO_1;  // YUV output
    case EntityId::YUV_OUTPUT_2:
      return isp7::NodeId::NODE_ID_YUVO_2;
    case EntityId::YUV_OUTPUT_3:
      return isp7::NodeId::NODE_ID_YUVO_3;
    case EntityId::YUV_OUTPUT_4:
      return isp7::NodeId::NODE_ID_YUVO_4;
    case EntityId::YUV_OUTPUT_5:
      return isp7::NodeId::NODE_ID_YUVO_5;
    case EntityId::DRZS4N_OUTPUT_1:
      return isp7::NodeId::NODE_ID_DRZS4NO_1;  // DRZS4N output
    case EntityId::DRZS4N_OUTPUT_3:
      return isp7::NodeId::NODE_ID_DRZS4NO_3;
    case EntityId::DRZB2N_OUTPUT_1:
      return NodeId::NODE_ID_DRZB2NO_1;
    case EntityId::RZH1N2T_OUTPUT_1:  // RZH1N2T outpu:
      return isp7::NodeId::NODE_ID_RZH1N2TO_1;
    case EntityId::RZH1N2T_OUTPUT_2:
      return isp7::NodeId::NODE_ID_RZH1N2TO_2;
    case EntityId::RZH1N2T_OUTPUT_3:
      return isp7::NodeId::NODE_ID_RZH1N2TO_3;
    case EntityId::SVIMGO_OUTPUT_1:  // RZH1N2T outpu:
      return isp7::NodeId::NODE_ID_SVIMGO_1;
    case EntityId::SVIMGO_OUTPUT_2:
      return isp7::NodeId::NODE_ID_SVIMGO_2;
    case EntityId::EXTMETA_OUTPUT_0:
      return isp7::NodeId::NODE_ID_EXTMETA_STATS_0;
    case EntityId::EXTMETA_OUTPUT_1:
      return isp7::NodeId::NODE_ID_EXTMETA_STATS_1;
    case EntityId::EXTMETA_OUTPUT_2:
      return isp7::NodeId::NODE_ID_EXTMETA_STATS_2;
    case EntityId::IPU_OUTPUT:
      return isp7::NodeId::NODE_ID_IPUO;
    case EntityId::CAMSV_EXT_OUTPUT:
      return isp7::NodeId::NODE_ID_SV_EXT_STREAM;
    default:
      CAM_ULOGM_ASSERT(false, "invalid entity ID(%s)",
                       StringProvider::toString(entityId).c_str());
      return isp7::NodeId::NODE_ID_UNKNOWN;
  }
}

PipeStream::EntityId PipeStream::toEntityId(NodeId nodeId) {
  switch (nodeId) {
    case isp7::NodeId::NODE_ID_RAWI_2:  // RAW input/output
      return EntityId::RAW_INPUT_2;
    case isp7::NodeId::NODE_ID_MAIN_STREAM:
      return EntityId::RAW_OUTPUT;
    case isp7::NodeId::NODE_ID_SV_MAIN_STREAM:
      return EntityId::CAMSV_OUTPUT;
    case isp7::NodeId::NODE_ID_META_STATS_CFG:  // meta input/output
      return EntityId::META_INPUT;
    case isp7::NodeId::NODE_ID_META_STATS_0:
      return EntityId::META_OUTPUT_0;
    case isp7::NodeId::NODE_ID_META_STATS_1:
      return EntityId::META_OUTPUT_1;
    case isp7::NodeId::NODE_ID_MRAW_META_STATS_CFG:
      return EntityId::MRAW_META_INPUT;
    case isp7::NodeId::NODE_ID_MRAW_META_STATS_0:
      return EntityId::MRAW_META_OUTPUT_0;
    case isp7::NodeId::NODE_ID_YUVO_1:  // YUV output
      return EntityId::YUV_OUTPUT_1;
    case isp7::NodeId::NODE_ID_YUVO_2:
      return EntityId::YUV_OUTPUT_2;
    case isp7::NodeId::NODE_ID_YUVO_3:
      return EntityId::YUV_OUTPUT_3;
    case isp7::NodeId::NODE_ID_YUVO_4:
      return EntityId::YUV_OUTPUT_4;
    case isp7::NodeId::NODE_ID_YUVO_5:
      return EntityId::YUV_OUTPUT_5;
    case isp7::NodeId::NODE_ID_DRZS4NO_1:  // DRZS4N output
      return EntityId::DRZS4N_OUTPUT_1;
    case isp7::NodeId::NODE_ID_DRZS4NO_3:
      return EntityId::DRZS4N_OUTPUT_3;
    case isp7::NodeId::NODE_ID_DRZB2NO_1:
      return EntityId::DRZB2N_OUTPUT_1;
    case isp7::NodeId::NODE_ID_RZH1N2TO_1:
      return EntityId::RZH1N2T_OUTPUT_1;  // RZH1N2T output
    case isp7::NodeId::NODE_ID_RZH1N2TO_2:
      return EntityId::RZH1N2T_OUTPUT_2;
    case isp7::NodeId::NODE_ID_RZH1N2TO_3:
      return EntityId::RZH1N2T_OUTPUT_3;
    case isp7::NodeId::NODE_ID_SVIMGO_1:
      return EntityId::SVIMGO_OUTPUT_1;  // RZH1N2T output
    case isp7::NodeId::NODE_ID_SVIMGO_2:
      return EntityId::SVIMGO_OUTPUT_2;
    case isp7::NodeId::NODE_ID_EXTMETA_STATS_0:
      return EntityId::EXTMETA_OUTPUT_0;
    case isp7::NodeId::NODE_ID_EXTMETA_STATS_1:
      return EntityId::EXTMETA_OUTPUT_1;
    case isp7::NodeId::NODE_ID_EXTMETA_STATS_2:
      return EntityId::EXTMETA_OUTPUT_2;
    case isp7::NodeId::NODE_ID_IPUO:
      return EntityId::IPU_OUTPUT;
    case isp7::NodeId::NODE_ID_SV_EXT_STREAM:
      return EntityId::CAMSV_EXT_OUTPUT;
    default:
      CAM_ULOGM_ASSERT(false, "invalid node ID(%s)",
                       StringProvider::toString(nodeId).c_str());
      return EntityId::UNKNOWN_ENTITY;
  }
}

PipeStream::EntityId PipeStream::toEngineEntityId(
    const std::string& enginePrefix) const {
  static std::unordered_map<std::string, EntityId> ENTITY_MAP{
      // engine prefix
      {pipemgr_->kDefs_.raw_prefix, EntityId::RAW},
      {pipemgr_->kDefs_.camsv_prefix, EntityId::CAMSV},
      {pipemgr_->kDefs_.mraw_prefix, EntityId::MRAW},
  };

  auto search = ENTITY_MAP.find(enginePrefix);
  if (search != ENTITY_MAP.end()) {
    LOGV("find existing entityId(%u) with enginePrefix(%s)",
         NSCam::toLiteral(search->second), enginePrefix.c_str());
    return search->second;
  }

  LOGE("unknown entity name(%s)", enginePrefix.c_str());
  return EntityId::UNKNOWN_ENTITY;
}

PipeStream::EntityId PipeStream::toStreamEntityId(
    const std::string& engineName,
    const std::string& streamSuffix) const {
  static std::unordered_map<std::string, EntityId> ENTITY_MAP{
      // stream suffix
      {pipemgr_->kDefs_.ipuo_sink_suffix, EntityId::IPU_OUTPUT},
      {pipemgr_->kDefs_.rawi_2_suffix, EntityId::RAW_INPUT_2},
      {pipemgr_->kDefs_.tuning_sink_1_suffix, EntityId::META_OUTPUT_1},
      {pipemgr_->kDefs_.ext_sink_0_suffix, EntityId::EXTMETA_OUTPUT_0},
      {pipemgr_->kDefs_.ext_sink_1_suffix, EntityId::EXTMETA_OUTPUT_1},
      {pipemgr_->kDefs_.ext_sink_2_suffix, EntityId::EXTMETA_OUTPUT_2},
      {pipemgr_->kDefs_.yuvo_sink_1_suffix, EntityId::YUV_OUTPUT_1},
      {pipemgr_->kDefs_.yuvo_sink_2_suffix, EntityId::YUV_OUTPUT_2},
      {pipemgr_->kDefs_.yuvo_sink_3_suffix, EntityId::YUV_OUTPUT_3},
      {pipemgr_->kDefs_.yuvo_sink_4_suffix, EntityId::YUV_OUTPUT_4},
      {pipemgr_->kDefs_.yuvo_sink_5_suffix, EntityId::YUV_OUTPUT_5},
      {pipemgr_->kDefs_.drzs4no_sink_1_suffix, EntityId::DRZS4N_OUTPUT_1},
      {pipemgr_->kDefs_.drzs4no_sink_3_suffix, EntityId::DRZS4N_OUTPUT_3},
      {pipemgr_->kDefs_.drzb2no_sink_1_suffix, EntityId::DRZB2N_OUTPUT_1},
      {pipemgr_->kDefs_.rzh1n2to_sink_1_suffix, EntityId::RZH1N2T_OUTPUT_1},
      {pipemgr_->kDefs_.rzh1n2to_sink_2_suffix, EntityId::RZH1N2T_OUTPUT_2},
      {pipemgr_->kDefs_.rzh1n2to_sink_3_suffix, EntityId::RZH1N2T_OUTPUT_3},
      {pipemgr_->kDefs_.sv_imgo_sink_1_suffix, EntityId::SVIMGO_OUTPUT_1},
      {pipemgr_->kDefs_.sv_imgo_sink_2_suffix, EntityId::SVIMGO_OUTPUT_2},
  };

  auto search = ENTITY_MAP.find(streamSuffix);
  if (search != ENTITY_MAP.end()) {
    LOGV("find existing entityId(%u) with streamSuffix(%s)",
         NSCam::toLiteral(search->second), streamSuffix.c_str());
    return search->second;
  } else if (engineName.find(pipemgr_->kDefs_.raw_prefix) !=
             std::string::npos) {
    if (pipemgr_->kDefs_.raw_sink_suffix.find(streamSuffix) !=
        std::string::npos) {
      // edge case: stream suffix(main-stream) is
      // not unique between raw and camsv engine
      return EntityId::RAW_OUTPUT;
    } else if (pipemgr_->kDefs_.tuning_source_suffix.find(streamSuffix) !=
               std::string::npos) {
      // edge case: stream suffix(meta-input) is
      // not unique between raw and mraw engine
      return EntityId::META_INPUT;
    } else if (pipemgr_->kDefs_.tuning_sink_0_suffix.find(streamSuffix) !=
               std::string::npos) {
      // edge case: stream suffix(partial-meta-0) is
      // not unique between raw and mraw engine
      return EntityId::META_OUTPUT_0;
    }
  } else if (engineName.find(pipemgr_->kDefs_.camsv_prefix) !=
             std::string::npos) {
    if (pipemgr_->kDefs_.camsv_sink_suffix.find(streamSuffix) !=
        std::string::npos) {
      // edge case: stream suffix(main-stream) is
      // not unique between raw and camsv engine
      return EntityId::CAMSV_OUTPUT;
    } else if (pipemgr_->kDefs_.camsv_ext_sink_suffix.find(streamSuffix) !=
        std::string::npos) {
      return EntityId::CAMSV_EXT_OUTPUT;
    }
  } else if (engineName.find(pipemgr_->kDefs_.mraw_prefix) !=
             std::string::npos) {
    if (pipemgr_->kDefs_.mraw_tuning_source_suffix.find(streamSuffix) !=
        std::string::npos) {
      // edge case: stream suffix(meta-input) is
      // not unique between raw and mraw engine
      return EntityId::MRAW_META_INPUT;
    } else if (pipemgr_->kDefs_.mraw_tuning_sink_0_suffix.find(streamSuffix) !=
               std::string::npos) {
      // edge case: stream suffix(partial-meta-0) is
      // not unique between raw and mraw engine
      return EntityId::MRAW_META_OUTPUT_0;
    }
  }

  LOGE("unknown entity name(%s)", streamSuffix.c_str());
  return EntityId::UNKNOWN_ENTITY;
}

int32_t PipeStream::addMediaEntity(EntityId id, SharedMediaEntity&& entity) {
  CAM_ULOGM_ASSERT(camsysPipelineSet_.count(id) == 0,
                   "duplicated media entity(%s) found, please check it",
                   entity->getName());

  camsysPipelineSet_[id] = std::move(entity);

  return NSCam::toLiteral(EPipeMgr::NO_ERROR);
}

bool PipeStream::isState(PipeStream::State state) const {
  std::lock_guard<std::mutex> _l(stateLock_);
  return state_ == state ? true : false;
}

bool PipeStream::isActive() const {
  return isState(State::ACTIVE);
}

bool PipeStream::isSuspend() const {
  return isState(State::SUSPEND);
}

bool PipeStream::isIdle() const {
  return isState(State::IDLE) || isState(State::INIT);
}

bool PipeStream::isSwitching() const {
  return isSwitching_.load(std::memory_order_acquire);
}

void PipeStream::switching(bool process) {
  isSwitching_.store(process, std::memory_order_release);
}

bool PipeStream::isBufSetup() const {
  return isVideoNodeBufRequested_.load(std::memory_order_acquire);
}

void PipeStream::updateBufSetupStatus(bool hasBuf) {
  isVideoNodeBufRequested_.store(hasBuf, std::memory_order_release);
}

int32_t PipeStream::transitState(PipeStream::State state) {
  {
    std::lock_guard<std::mutex> _l(stateLock_);
    LOGD("engine(%s) id(%u) %s => %s",
        StringProvider::toString(engineType_).c_str(), engineId_,
        toString(state_).c_str(), toString(state).c_str());

    if (isStateTransitionLocked(State::IDLE, State::SUSPEND, state) ||
        isStateTransitionLocked(State::SUSPEND, State::IDLE, state)) {
      LOGW("state transition(%s => %s)", toString(state_).c_str(),
          toString(state).c_str());
    }

    state_ = state;
  }

  if (state != State::ACTIVE) {
    {
      std::lock_guard _l(sensorPipeJobQueueLock_);
      sensorPipeJobQueueCv_.notify_one();
    }
    {
      std::lock_guard _l(rawPipeJobQueueLock_);
      rawPipeJobQueueCv_.notify_one();
    }
  }

  return NSCam::toLiteral(EPipeMgr::NO_ERROR);
}

EngineType PipeStream::getEngineType() const {
  return engineType_;
}

EngineType PipeStream::toEngineType(NodeId nodeId) {
  switch (nodeId) {
    // stream: raw [2] input
    case NODE_ID_RAWI_2:
    // stream: raw output
    case NODE_ID_MAIN_STREAM:
    // stream: tuing input
    case NODE_ID_META_STATS_CFG:
    // stream: tuing [0-1] output
    case NODE_ID_META_STATS_0:
    case NODE_ID_META_STATS_1:
    // stream: yuv [1-5] output
    case NODE_ID_YUVO_1:
    case NODE_ID_YUVO_2:
    case NODE_ID_YUVO_3:
    case NODE_ID_YUVO_4:
    case NODE_ID_YUVO_5:
    // stream: drzs4n [1,3] output
    case NODE_ID_DRZS4NO_1:
    case NODE_ID_DRZS4NO_3:
    // stream: drzb2n [1] output
    case NODE_ID_DRZB2NO_1:
    // stream: rzh1n2t [1-3] output
    case NODE_ID_RZH1N2TO_1:
    case NODE_ID_RZH1N2TO_2:
    case NODE_ID_RZH1N2TO_3:
    case NODE_ID_SVIMGO_1:
    case NODE_ID_SVIMGO_2:
    case NODE_ID_EXTMETA_STATS_0:
    case NODE_ID_EXTMETA_STATS_1:
    case NODE_ID_EXTMETA_STATS_2:
    case NODE_ID_IPUO:
      return EngineType::RAW;
    // stream: camsv output
    case NODE_ID_SV_MAIN_STREAM:
    case NODE_ID_SV_EXT_STREAM:
      return EngineType::CAMSV;
    // stream: mraw tuing input
    case NODE_ID_MRAW_META_STATS_CFG:
    // stream: mraw tuing output
    case NODE_ID_MRAW_META_STATS_0:
      return EngineType::MRAW;
    default:
      CAM_ULOGM_ASSERT(false, "invalid node id(%d), please check it", nodeId);
      return EngineType::RAW;
  }
}

uint32_t PipeStream::getEngineId() const {
  return engineId_;
}

SharedMediaEntity PipeStream::getEngine() const {
  return camsysPipelineSet_.at(engineEntityId_);
}

/**
 * Return specific sensor stream node buffer pool.
 * If the target buffer pool is not exist currently, create it.
 *
 * @param[in]
 */
std::shared_ptr<V4L2BufferPool> PipeStream::getBufferPool(isp7::NodeId nodeId) {
  if (nodeId <= isp7::NodeId::NODE_ID_UNKNOWN || nodeId >= NODE_ID_MAX) {
    LOGE("invalid NodeId(%s)", StringProvider::toString(nodeId).c_str());
    return nullptr;
  }

  // find the target buffer pool
  {
    std::shared_lock<std::shared_mutex> _l(bufferPoolLock_);
    auto search = bufferPool_.find(nodeId);
    // return if found
    if (search != bufferPool_.end()) {
      LOGV("found bufferPool for node(%s)",
            StringProvider::toString(nodeId).c_str());
      return search->second;
    }
  }

  // otherwise, create it
  std::lock_guard<std::shared_mutex> _l(bufferPoolLock_);
  auto[it, success] = bufferPool_.try_emplace(
      nodeId, std::move(std::make_shared<V4L2BufferPool>()));
  CAM_ULOGM_ASSERT(success, "add buffer pool failed");

  return it->second;
}

SharedMediaEntity PipeStream::getStream(pipemgr::isp7::NodeId nodeId) const {
  auto search = camsysPipelineSet_.find(PipeStream::toEntityId(nodeId));
  if (search == camsysPipelineSet_.end()) {
    LOGE("cannot find stream with nodeId(%d=%s) from engine(%s)", nodeId,
         StringProvider::toString(nodeId).c_str(), engineName_.c_str());
    return nullptr;
  }

  return search->second;
}

std::unordered_map<PipeStream::EntityId, SharedMediaEntity>
PipeStream::getPipelineSet() const {
  return camsysPipelineSet_;
}

bool PipeStream::belongs(const std::string& engineName) const {
  return engineName_.compare(engineName) == 0;
}

bool PipeStream::isStateTransitionLocked(State oldState,
                                         State newState,
                                         State expectedNewState) const {
  return state_ == oldState && expectedNewState == newState;
}

bool PipeStream::contains(pipemgr::isp7::NodeId nodeId) {
  return !getStream(nodeId) ? false : true;
}

int32_t PipeStream::wait() {
  auto tag = pipeStreamPrefix_ + __FUNCTION__;
  CAM_TRACE_NAME(tag.c_str());

  std::unique_lock<std::mutex> _l(waitDrainLock_);
  while (!isDrain_)
    waitDrainCv_.wait(_l);
  isDrain_ = false;
  return 0;
}

int32_t PipeStream::notify() {
  auto tag = pipeStreamPrefix_ + __FUNCTION__;
  CAM_TRACE_NAME(tag.c_str());

  std::lock_guard<std::mutex> _l(waitDrainLock_);
  isDrain_ = true;
  waitDrainCv_.notify_one();
  return 0;
}

void PipeStream::clearNotification() {
  auto tag = pipeStreamPrefix_ + __FUNCTION__;
  CAM_TRACE_NAME(tag.c_str());

  std::lock_guard<std::mutex> _l(waitDrainLock_);
  if (UNLIKELY(isDrain_)) {
    LOGW("engine(%s) has been drained before, clear the notification...",
      engineName_.c_str());
    isDrain_ = false;
  }
}

/**
 * Enqueue a buffer
 *
 * @param[in] requestFd: the request user expects the buffer to bind to
 * @param[in] sensorId: the pipeline with sensor id to enqueue buffer to
 * @param[in] nodeId: DMA video device the buffer belongs to
 * @param[in] bufIdx: the index of buffer pool
 * @return status code
 */
int32_t PipeStream::enque(int32_t requestFd,
                          uint32_t sensorId,
                          NodeId nodeId,
                          uint32_t bufFd,
                          uint32_t& bufIdx,
                          SyncCache syncCache) {
  CAM_TRACE_NAME(!CAM_TRACE_ENABLED()? "" :
      (pipeStreamPrefix_ + __FUNCTION__
       + "(" + std::to_string(nodeId) + ")").c_str());

  // return error if buffer pool is invalid
  auto bufferPool = getBufferPool(nodeId);
  if (UNLIKELY(!bufferPool)) {
    LOGE("get BufferPool failed with sensorId(%u) node(%s)", sensorId,
         StringProvider::toString(nodeId).c_str());
    return NSCam::toLiteral(EPipeMgr::ERROR);
  }

  auto& videoNode(bufferPool->videoNode);

  // debugging purpose, paired with deque()
  if (UNLIKELY(pipemgr_->isBufferDumpEnable() &&
               pipemgr_->isDumpFolderExist())) {
    std::lock_guard<std::mutex> _l(bufferPool->streamInfoLock);
    const unsigned int size = bufferPool->streamInfo->sizeImage;
    if (size > 0) {
      int prot = PROT_READ | PROT_WRITE;
      int map_flags = MAP_SHARED;
      void *ptr = mmap64(NULL, size, prot, map_flags, bufFd, 0);
      if (ptr == MAP_FAILED) {
        LOGE("mmap failed: %s, size:%d", strerror(errno), size);
        return -errno;
      }

      bufferPool->streamInfo->pool.mappedBufPool.push_back(ptr);
      LOGD("enque map va stored size:%d, streamInfo:%p, bufpool size:%lu",
           size, bufferPool->streamInfo.get(),
           bufferPool->streamInfo->pool.mappedBufPool.size());
    }
  }

  // NOTE: cannot enque with an empty buffer pool
  const auto bufferPoolSize(bufferPool->bufPool.size());
  if (UNLIKELY(bufferPoolSize == 0)) {
      LOGE("[%d=%s] requestFd(%d) sensorId(%d) bufFd(%d) " \
      "bufPoolSize(%zu): " \
      "invalid buffer pool size, please configure pipeline" \
      "before enqueuing buffer",
      nodeId, StringProvider::toString(nodeId).c_str(),
      requestFd, sensorId, bufFd, bufferPoolSize);

      return NSCam::toLiteral(EPipeMgr::ERROR);
  }

  LOGV("before: %s", bufferPool->msg().c_str());
  auto buffer(bufferPool->getV4L2Buffer(bufFd));
  LOGV("after: %s", bufferPool->msg().c_str());
  buffer.SetRequestFd(static_cast<int>(requestFd));

  // Default Sync Cache Policy:
  // Priority: syncCacheMap -> others.
  // syncCacheMap: for specific video node control.
  // V4L2_BUF_TYPE_VIDEO_CAPTURE/OUTPUT: no need sync, need flags.
  // V4L2_BUF_TYPE_META_CAPTURE/OUTPUT: need sync, no need flags.
  if (syncCache == SyncCache::SYNC_CACHE_DEFAULT) {
    auto it = syncCacheMap_.find(nodeId);
    if (it != syncCacheMap_.end()) {
      if (!it->second) buffer.DisableSyncCache();
    } else {
      if (!v4l2_type_is_meta(buffer.Type())) buffer.DisableSyncCache();
    }
  } else if (syncCache == SyncCache::SYNC_CACHE_DISABLE) {
    buffer.DisableSyncCache();
  }

  for (int i = 0; i < buffer.NumPlane(); i++)
    buffer.SetFd(bufFd, i);

  DLOGD(
      "[%d=%s] requestFd(%d) sensorId(%d) bufFd(%d) "
      "bufPoolSize(%zu) bufIndex(%d) inflightReqSize(%zu) "
      "bufType(%d) bufFlag(0x%08x)",
      nodeId, StringProvider::toString(nodeId).c_str(),
      requestFd, sensorId, bufFd, bufferPoolSize, buffer.Index(),
      bufferPool->inFlightRequestSize.load(std::memory_order_relaxed),
      buffer.Type(), buffer.Flags());

  int32_t status = NSCam::toLiteral(EPipeMgr::NO_ERROR);
  {
    std::lock_guard<std::mutex> _l(enqLock_);
    status = videoNode->PutFrame(&buffer);
  }

  LOGE_IF(UNLIKELY(status != NSCam::toLiteral(EPipeMgr::NO_ERROR)),
      "[%d:%s] sensorId(%d) requestFd(%d) "
      "bufPoolSize(%zu) bufIndex(%d) inflightReqSize(%zu) "
       "v4l2_buffer{%s}",
      nodeId, StringProvider::toString(nodeId).c_str(),
      sensorId, requestFd, bufferPoolSize, buffer.Index(),
      bufferPool->inFlightRequestSize.load(std::memory_order_relaxed),
      buffer.Msg().c_str());

  CAM_ULOGM_ASSERT(LIKELY(status == NSCam::toLiteral(EPipeMgr::NO_ERROR)),
    "PutFrame Error, errorno(%d) (%s)", status, strerror(errno));

  // transit from ACQUIRED to QUEUED
  bufferPool->transitState(buffer, V4L2Buffer::BufferState::QUEUED);
  ++(bufferPool->inFlightRequestSize);

  bufIdx = buffer.Index();

  return status;
}

/**
 * Register a job for tracking.
 *
 * @param[in] job: Job descriptor for a frame which can include multiple
 *                  DMA information.
 * @param[in] listener: used to notify the caller if
 * the job registration is done.
 * @param[in] topPriority: add the job to the front of the job queue if true.
 * otherwise add to the back instead.
 * @return status code: EPipeMgr::NO_ERROR means normal, otherwise means error
 */
EPipeMgr PipeStream::registerJob(const SensorPipeJob& job, bool topPriority) {
  std::lock_guard<std::mutex> _l(sensorPipeJobQueueLock_);
  return registerJobLocked(job, topPriority, true);
}

EPipeMgr PipeStream::registerJobLocked(
  const SensorPipeJob& job, bool topPriority, bool notifyJobListener) {
  if (LIKELY(!topPriority))
    sensorPipeJobQueue_.push_back(job);
  else
    sensorPipeJobQueue_.push_front(job);

  sensorPipeJobQueueCv_.notify_one();

  if (LIKELY(job.listener && notifyJobListener)) {
    job.listener->onJobAvailable();
  } else if (!job.listener) {
    LOGW(JOB_PRI " sensorId(%d) requestFd(%d) has no listener",
      JOB_NUM(job.getJobId()), job.sensorId_, job.getRequestFd());
  }

  if (UNLIKELY(isSwitching())) {
    if (sensorPipeJobQueue_.front().sensorId_ !=
        sensorPipeJobQueue_.back().sensorId_) {
    LOGW("engine(%s) " JOB_PRI " requestFd(%d) topPriority(%d) "
         "is switching from sensorId(%d) to sensorId(%d)",
        engineName_.c_str(), JOB_NUM(job.getJobId()), job.getRequestFd(),
        topPriority, sensorPipeJobQueue_.front().sensorId_,
        sensorPipeJobQueue_.back().sensorId_);
    } else {
    LOGW("engine(%s) " JOB_PRI " requestFd(%d) topPriority(%d) "
         "is switching",
        engineName_.c_str(), JOB_NUM(job.getJobId()), job.getRequestFd(),
        topPriority);
    }
  }

  return EPipeMgr::NO_ERROR;
}

/**
 * Register a rawPipe job for tracking.
 *
 * @param[in] job: Job descriptor for a frame which can include multiple
 *                  DMA information.
 * @return status code: EPipeMgr::NO_ERROR means normal, otherwise means error
 */
EPipeMgr PipeStream::registerRawPipeJob(const RawPipeJob& job,
                                        bool topPriority) {
  std::lock_guard<std::mutex> _l(rawPipeJobQueueLock_);
  return registerRawPipeJobLocked(job, topPriority, true);
}

EPipeMgr PipeStream::registerRawPipeJobLocked(
  const RawPipeJob& job, bool topPriority, bool notifyJobListener) {
  if (LIKELY(!topPriority))
    rawPipeJobQueue_.push_back(job);
  else
    rawPipeJobQueue_.push_front(job);

  rawPipeJobQueueCv_.notify_one();

  if (LIKELY(job.listener && notifyJobListener)) {
    job.listener->onJobAvailable();
  } else if (!job.listener) {
    LOGW(JOB_PRI " rawPipeId(%d) requestFd(%d) has no listener",
      JOB_NUM(job.getJobId()), job.rawpipeid_, job.getRequestFd());
  }

  if (UNLIKELY(isSwitching())) {
    if (rawPipeJobQueue_.front().rawpipeid_ !=
        rawPipeJobQueue_.back().rawpipeid_) {
    LOGW("engine(%s) " JOB_PRI " requestFd(%d) topPriority(%d) "
         "is switching from rawPipeId(%d) to rawPipeId(%d)",
        engineName_.c_str(), JOB_NUM(job.getJobId()), job.getRequestFd(),
        topPriority, rawPipeJobQueue_.front().rawpipeid_,
        rawPipeJobQueue_.back().rawpipeid_);
    } else {
    LOGW("engine(%s) " JOB_PRI " requestFd(%d) topPriority(%d) "
         "is switching",
        engineName_.c_str(), JOB_NUM(job.getJobId()), job.getRequestFd(),
        topPriority);
    }
  }

  return EPipeMgr::NO_ERROR;
}

/**
 * Deregister a job from tracking.
 *
 * @param[in] job: Job descriptor for a frame which can include multiple
 *                  DMA information.
 * @return status code: EPipeMgr::NO_ERROR means normal,
 * EPipeMgr::ERROR means error
 */
EPipeMgr PipeStream::deregisterJob(const SensorPipeJob& job) {
  std::lock_guard<std::mutex> _l(sensorPipeJobQueueLock_);
  return deregisterJobLocked(job);
}

EPipeMgr PipeStream::deregisterJobLocked(const SensorPipeJob& job) {
  for (auto it = sensorPipeJobQueue_.begin();
       it != sensorPipeJobQueue_.end(); ) {
    // remove the matched job from the job queue
    if (it->sensorId_      == job.sensorId_ &&
        it->getJobId()     == job.getJobId() &&
        it->getRequestFd() == job.getRequestFd()) {
          it = sensorPipeJobQueue_.erase(it);
          return EPipeMgr::NO_ERROR;
    } else {
      ++it;
    }
  }

  LOGW("cannot find " JOB_PRI " of sensorId(%d), "
       "it may has been deregistered before", JOB_NUM(job.getJobId()),
       job.sensorId_);

  return EPipeMgr::ERROR;
}

/**
 * Deregister a job from tracking.
 *
 * @param[in] job: Job descriptor for a frame which can include multiple
 *                  DMA information.
 * @return status code: EPipeMgr::NO_ERROR means normal,
 * EPipeMgr::NO_OPERATION means error
 */
EPipeMgr PipeStream::deregisterRawPipeJob(const RawPipeJob& job) {
  std::lock_guard<std::mutex> _l(rawPipeJobQueueLock_);
  return deregisterRawPipeJobLocked(job);
}

EPipeMgr PipeStream::deregisterRawPipeJobLocked(const RawPipeJob& job) {
  for (auto it = rawPipeJobQueue_.begin();
       it != rawPipeJobQueue_.end(); ) {
    // remove the matched job from the job queue
    if (it->rawpipeid_     == job.rawpipeid_ &&
        it->getJobId()     == job.getJobId() &&
        it->getRequestFd() == job.getRequestFd()) {
          it = rawPipeJobQueue_.erase(it);
          return EPipeMgr::NO_ERROR;
    } else {
      ++it;
    }
  }

  LOGW("cannot find " JOB_PRI " of rawpipeId(%d), "
       "it may has been deregistered before", JOB_NUM(job.getJobId()),
       job.rawpipeid_);

  return EPipeMgr::ERROR;
}

/**
 * A helper function that operates deregisterJob() and registerJob() atomically
 * NOTE: Use this helper will not invoke job listener since the job is
 * usually partially updated.
 *
 * @param[in] job: Job descriptor for a frame which can include multiple
 *                  DMA information.
 * @return status code: EPipeMgr::NO_ERROR means normal,
 * EPipeMgr::NO_OPERATION means error
 */
EPipeMgr PipeStream::deregisterAndRegisterJob(
  const SensorPipeJob& job, bool topPriority) {
  std::lock_guard<std::mutex> _l(sensorPipeJobQueueLock_);

  auto status = deregisterJobLocked(job);
  if (UNLIKELY(status != EPipeMgr::NO_ERROR))
    return status;

  return registerJobLocked(job, topPriority, false);
}

/**
 * A helper function that operates deregisterRawPipeJob() and registerRawPipeJob()
 * atomically
 * NOTE: Use this helper will not invoke job listener since the job is
 * usually partially updated.
 *
 * @param[in] job: Job descriptor for a frame which can include multiple
 *                  DMA information.
 * @return status code: EPipeMgr::NO_ERROR means normal,
 * EPipeMgr::NO_OPERATION means error
 */
EPipeMgr PipeStream::deregisterAndRegisterRawPipeJob(
  const RawPipeJob& job, bool topPriority) {
  std::lock_guard<std::mutex> _l(rawPipeJobQueueLock_);

  auto status = deregisterRawPipeJobLocked(job);
  if (UNLIKELY(status != EPipeMgr::NO_ERROR))
    return status;

  return registerRawPipeJobLocked(job, topPriority, false);
}

/**
 * Check if the front job of the job queue belongs to a SensorPipe
 *
 * @return status code: EPipeMgr::NO_ERROR means normal, otherwise means error
 */
bool PipeStream::hasFrontJob(isp7::SensorId sensorId) const {
  std::lock_guard<std::mutex> _l(sensorPipeJobQueueLock_);
  return hasFrontJobLocked(sensorId);
}

bool PipeStream::hasFrontJobLocked(isp7::SensorId sensorId) const {
  if (sensorPipeJobQueue_.empty())
    return false;

  return sensorPipeJobQueue_.front().sensorId_ == sensorId;
}

/**
 * Check if the front job of the job queue belongs to a RawPipe
 *
 * @return status code: EPipeMgr::NO_ERROR means normal, otherwise means error
 */
bool PipeStream::hasFrontRawPipeJob(const uint32_t rawPipeId) const {
  std::lock_guard<std::mutex> _l(rawPipeJobQueueLock_);
  return hasFrontRawPipeJobLocked(rawPipeId);
}

bool PipeStream::hasFrontRawPipeJobLocked(const uint32_t rawPipeId) const {
  if (rawPipeJobQueue_.empty())
    return false;

  return rawPipeJobQueue_.front().rawpipeid_ == rawPipeId;
}

/**
 * Returns a copied front job belonging to sensorId, otherwise an empty
 * job is returned.
 *
 * @return a pair consisting of a copied front job from the job queue
 * (or an empty job if either the job queue is empty
 *  or the front job in the job queue does not belong to sensorId)
 * and a bool denoting whether the job is valid
 */
std::pair<SensorPipeJob, bool> PipeStream::frontJob(
  isp7::SensorId sensorId) {
  std::lock_guard<std::mutex> _l(sensorPipeJobQueueLock_);

  if (!hasFrontJobLocked(sensorId))
    return { SensorPipeJob(), false };

  return { sensorPipeJobQueue_.front(), true };
}

std::pair<RawPipeJob, bool> PipeStream::frontRawPipeJob(
  const uint32_t rawPipeId) {
  std::lock_guard<std::mutex> _l(rawPipeJobQueueLock_);

  if (hasFrontRawPipeJobLocked(rawPipeId))
    return {rawPipeJobQueue_.front(), true};

  return {RawPipeJob(), false};
}

int32_t PipeStream::updateInflightJob(SensorPipeJob& job) {
  std::lock_guard<std::mutex> _l(sensorPipeJobQueueLock_);
  if (UNLIKELY(sensorPipeJobQueue_.empty())) {
    LOGE("has no job in the job queue, do nothing");
    return NSCam::toLiteral(EPipeMgr::ERROR);
  }
  for (auto& inflightJob : sensorPipeJobQueue_) {
    if (job.sensorId_ == inflightJob.sensorId_ &&
        job.getJobId() == inflightJob.getJobId()) {
      inflightJob = job;
      return NSCam::toLiteral(EPipeMgr::NO_ERROR);
    }
  }
  LOGE("cannot find job " JOB_PRI " sensorId(%d)",
        JOB_NUM(job.getJobId()), job.sensorId_);
  return NSCam::toLiteral(EPipeMgr::ERROR);
}

int32_t PipeStream::updateInflightJob(RawPipeJob& job) {
  std::lock_guard<std::mutex> _l(rawPipeJobQueueLock_);
  if (UNLIKELY(rawPipeJobQueue_.empty())) {
    LOGE("has no job in the job queue, do nothing");
    return NSCam::toLiteral(EPipeMgr::ERROR);
  }
  for (auto& inflightJob : rawPipeJobQueue_) {
    if (job.rawpipeid_ == inflightJob.rawpipeid_ &&
        job.getJobId() == inflightJob.getJobId()) {
      inflightJob = job;
      return NSCam::toLiteral(EPipeMgr::NO_ERROR);
    }
  }
  LOGE("cannot find job " JOB_PRI " rawpipeId(%d)",
        JOB_NUM(job.getJobId()), job.rawpipeid_);
  return NSCam::toLiteral(EPipeMgr::ERROR);
}

/**
 * Update the NodeId's DataInfo to the oldest inflight job having undone frame.
 *
 * @param[in] sensorId: the sensor id to find its undone job
 * @param[in] dataInfo: DataInfo with filled timestamp and buffer status
 * @param[in] job: job to be filled
 * @return the first element is EPipeMgr::NO_ERROR if
 * the data info is updated successfully;
 * EPipeMgr::ERROR if the sensor pipe job queue is empty,
 * which happens the sensor pipe job queue becomes empty
 * by ISensorPipe::stop() while the deque flow is not finished yes.
 * otherwise EPipeMgr::ERROR is returned.
 *
 * the second element is meaningful if and only if
 * the first one is EPipeMgr::NO_ERROR;
 * it is true if the updated job is the front one of sensorPipeJobQueue.
 */
std::pair<int32_t, bool> PipeStream::updateInflightJob(
  isp7::SensorId sensorId, const DataInfo& dataInfo, SensorPipeJob& job,
  bool needFillTimestamp) {
  std::lock_guard<std::mutex> _l(sensorPipeJobQueueLock_);

  // the job queue is empty
  if (UNLIKELY(sensorPipeJobQueue_.empty())) {
    LOGW("sensorId(%d) nodeId(%d=%s) has no job in the job queue, do nothing",
      sensorId, dataInfo.id, StringProvider::toString(dataInfo.id).c_str());
    return { NSCam::toLiteral(EPipeMgr::ERROR), false };
  }

  // find the oldest inflight job of sensorId and update
  // its node data information
  size_t jobIndex = 0;
  for (auto&& inflightJob : sensorPipeJobQueue_) {
    if (sensorId != inflightJob.sensorId_) {
      ++jobIndex;
      continue;
    }

    for (auto& data : inflightJob.node_data) {
      if ((data.id != dataInfo.id) || (data.channelId != dataInfo.channelId) ||
          (data.frame_done != BufferState::FRAME_UNDONE))
        continue;

      // found it
      if (needFillTimestamp) {
        data.timestamp_boot = dataInfo.timestamp_boot;
        data.timestamp_mono = dataInfo.timestamp_mono;
      }
      data.frame_done = dataInfo.frame_done;

      // fill job
      job = inflightJob;

      CAM_TRACE_NAME(!CAM_TRACE_ENABLED()? "" :
          (std::string("req(") + std::to_string(job.requestFd_)
           + ") job(" + std::to_string(JOB_NUM_TOP_HALF(job.jobId_)) + "|" +
           std::to_string(JOB_NUM_BOTTOM_HALF(job.jobId_)) + ")").c_str());

      LOGV("sensorId(%d) " JOB_PRI " requestFd(%d) nodeId(%d:%s) "
           "badBuffer(%s)",
            sensorId,
            JOB_NUM(inflightJob.getJobId()), inflightJob.getRequestFd(),
            data.id, StringProvider::toString(data.id).c_str(),
            data.frame_done == FRAME_DONE_ERROR ? "1" : "0");

      return { NSCam::toLiteral(EPipeMgr::NO_ERROR),
               jobIndex == 0 ? true : false };
    }

    ++jobIndex;
  }

  // cannot find job
  LOGE("sensorId(%d) cannot find nodeId(%d=%s) with undone job",
    sensorId, dataInfo.id, StringProvider::toString(dataInfo.id).c_str());

  return { NSCam::toLiteral(EPipeMgr::ERROR), false };
}

/**
 * Update the NodeId's DataInfo to the oldest inflight job having undone frame.
 *
 * @param[in] rawPipeId: the rawPipe id to find its undone job
 * @param[in] dataInfo: DataInfo with filled timestamp and buffer status
 * @param[in] job: job to be filled
 * @return the first element is EPipeMgr::NO_ERROR if
 * the data info is updated successfully;
 * EPipeMgr::ERROR if the raw pipe job queue is empty,
 * which happens the raw pipe job queue becomes empty
 * by ISensorPipe::stop() while the deque flow is not finished yes.
 * otherwise EPipeMgr::ERROR is returned.
 *
 * the second element is meaningful if and only if
 * the first one is EPipeMgr::NO_ERROR;
 * it is true if the updated job is the front one of sensorPipeJobQueue.
 */
std::pair<int32_t, bool> PipeStream::updateInflightJob(
  uint32_t rawPipeId, const DataInfo& dataInfo, RawPipeJob& job,
  bool needFillTimestamp) {
  std::lock_guard<std::mutex> _l(rawPipeJobQueueLock_);

  // the job queue is empty
  if (UNLIKELY(rawPipeJobQueue_.empty())) {
    LOGW("rawPipeId(%d) nodeId(%d=%s) has no job in the job queue, do nothing",
          rawPipeId, dataInfo.id,
          StringProvider::toString(dataInfo.id).c_str());
    return { NSCam::toLiteral(EPipeMgr::ERROR), false };
  }

  // find the oldest inflight job of rawPipeId and update
  // its node data information
  size_t jobIndex = 0;
  for (auto&& inflightJob : rawPipeJobQueue_) {
    if (rawPipeId != inflightJob.rawpipeid_) {
      ++jobIndex;
      continue;
    }

    for (auto& data : inflightJob.node_data) {
      if ((data.id != dataInfo.id) || (data.channelId != dataInfo.channelId) ||
          (data.frame_done != BufferState::FRAME_UNDONE))
        continue;

      // found it
      if (needFillTimestamp) {
        data.timestamp_boot = dataInfo.timestamp_boot;
        data.timestamp_mono = dataInfo.timestamp_mono;
      }
      data.frame_done = dataInfo.frame_done;

      // fill job
      job = inflightJob;

      CAM_TRACE_NAME(!CAM_TRACE_ENABLED()? "" :
          (std::string("req(") + std::to_string(job.requestFd_)
           + ") job(" + std::to_string(JOB_NUM_TOP_HALF(job.jobId_)) + "|" +
           std::to_string(JOB_NUM_BOTTOM_HALF(job.jobId_)) + ")").c_str());

      LOGV("rawPipeId(%d) " JOB_PRI " requestFd(%d) nodeId(%d:%s) "
           "badBuffer(%s)",
            rawPipeId,
            JOB_NUM(inflightJob.getJobId()), inflightJob.getRequestFd(),
            data.id, StringProvider::toString(data.id).c_str(),
            data.frame_done == FRAME_DONE_ERROR ? "1" : "0");

      return { NSCam::toLiteral(EPipeMgr::NO_ERROR),
               jobIndex == 0 ? true : false };
    }

    ++jobIndex;
  }

  // cannot find job
  LOGE("rawPipeId(%d) cannot find nodeId(%d=%s) with undone job",
       rawPipeId, dataInfo.id, StringProvider::toString(dataInfo.id).c_str());

  return { NSCam::toLiteral(EPipeMgr::ERROR), false };
}

void PipeStream::getInflightJob(isp7::SensorId sensorId,
  const std::vector<AvailableNode>& availableNodes, SensorPipeJob& job) {
  std::lock_guard<std::mutex> _l(sensorPipeJobQueueLock_);
  if (UNLIKELY(sensorPipeJobQueue_.empty())) {
    LOGW("has no job in the job queue, do nothing");
    return;
  }
  // priority: job -> availableNode
  for (auto& inflightJob : sensorPipeJobQueue_) {
    if (sensorId != inflightJob.sensorId_)
      continue;
    for (auto& data : inflightJob.node_data) {
      if (data.frame_done == BufferState::FRAME_UNDONE) {
        for (auto& availableNode : availableNodes) {
          if (data.id == availableNode.nodeId_ &&
              data.channelId == availableNode.chId_) {
            job = inflightJob;
            return;
          }
        }
      }
    }
  }
  LOGE("cannot find job in sensorId(%d)", sensorId);
}

void PipeStream::getInflightRawPipeJob(const uint32_t rawPipeId,
  const std::vector<AvailableNode>& availableNodes, RawPipeJob& job) {
  std::lock_guard<std::mutex> _l(rawPipeJobQueueLock_);
  if (UNLIKELY(rawPipeJobQueue_.empty())) {
    LOGW("has no job in the job queue, do nothing");
    return;
  }
  for (auto& inflightJob : rawPipeJobQueue_) {
    if (rawPipeId != inflightJob.rawpipeid_)
      continue;
    for (auto& availableNode : availableNodes) {
      for (auto& data : inflightJob.node_data) {
        if (data.id == availableNode.nodeId_ &&
            data.channelId == availableNode.chId_ &&
            data.frame_done == BufferState::FRAME_UNDONE) {
          job = inflightJob;
          return;
        }
      }
    }
  }
  LOGE("cannot find job in rawPipeId(%d)", rawPipeId);
}

bool PipeStream::notifyFrontJob() const {
  std::lock_guard<std::mutex> _l(sensorPipeJobQueueLock_);

  if (sensorPipeJobQueue_.empty())
    return false;

  const auto& listener(sensorPipeJobQueue_.front().listener);
  if (listener) {
    listener->onJobAvailable();
    return true;
  }

  return false;
}

void PipeStream::waitForJob(isp7::SensorId sensorId) {
  CAM_TRACE_NAME(!CAM_TRACE_ENABLED()? "" :
      (pipeStreamPrefix_ + __FUNCTION__).c_str());

  std::unique_lock<std::mutex> _l(sensorPipeJobQueueLock_);
  sensorPipeJobQueueCv_.wait(_l, [this, &sensorId] {
    return (!sensorPipeJobQueue_.empty() &&
            sensorPipeJobQueue_.front().sensorId_ == sensorId) ||
           !isActive() ||
           exitWaitForJobId_ == sensorId;
  });
  // reset exitWaitForJobId_ for only use once within one sensorid
  if (exitWaitForJobId_ == sensorId)
    exitWaitForJobId_ = NO_SENSOR;
}

void PipeStream::notifyForJob(isp7::SensorId sensorId) {
  {
    std::lock_guard<std::mutex> _l(sensorPipeJobQueueLock_);
    exitWaitForJobId_ = sensorId;
  }
  sensorPipeJobQueueCv_.notify_all();
}

void PipeStream::waitForRawPipeJob(const uint32_t rawPipeId) {
  CAM_TRACE_NAME(!CAM_TRACE_ENABLED()? "" :
      (pipeStreamPrefix_ + __FUNCTION__).c_str());

  std::unique_lock<std::mutex> _l(rawPipeJobQueueLock_);
  rawPipeJobQueueCv_.wait(_l, [this, &rawPipeId] {
    return (!rawPipeJobQueue_.empty() &&
            rawPipeJobQueue_.front().rawpipeid_ == rawPipeId) ||
           !isActive();
  });
}

/**
 * Get the amount of jobs in the job queue.
 *
 * @return the amount of jobs in the job queue.
 */
std::size_t PipeStream::jobAmount() const {
  std::lock_guard<std::mutex> _l(sensorPipeJobQueueLock_);
  return sensorPipeJobQueue_.size();
}

/**
 * Get the amount of jobs in the rawPipejob queue.
 *
 * @return the amount of jobs in the rawPipejob queue.
 */
std::size_t PipeStream::rawPipeJobAmount() const {
  std::lock_guard<std::mutex> _l(rawPipeJobQueueLock_);
  return rawPipeJobQueue_.size();
}

void PipeStream::dumpJobQueue() const {
  CAM_ULOGM_ASSERT(LIKELY(engineType_ == EngineType::RAW),
    "%s() only supports RAW engine, please check it", __FUNCTION__);

  std::lock_guard<std::mutex> _l(sensorPipeJobQueueLock_);
  for (const auto& job : sensorPipeJobQueue_) {
    LOGD("sensorId(%d) " JOB_PRI " requestFd(%d)",
      job.sensorId_, JOB_NUM(job.getJobId()), job.getRequestFd());
  }
}

void PipeStream::dumpRawPipeJobQueue() const {
  CAM_ULOGM_ASSERT(LIKELY(engineType_ == EngineType::RAW),
    "%s() only supports RAW engine, please check it", __FUNCTION__);

  std::lock_guard<std::mutex> _l(rawPipeJobQueueLock_);
  for (const auto& job : rawPipeJobQueue_) {
    LOGD("rawPIpeId(%d) " JOB_PRI " requestFd(%d)",
          job.rawpipeid_, JOB_NUM(job.getJobId()), job.getRequestFd());
  }
}

/**
 * Check if all licenses in SensorPipeJobQueue are released
 *
 * @return true if all licenses are released
 */
bool PipeStream::isAllLicenseRelease() const {
  std::lock_guard<std::mutex> _l(sensorPipeJobQueueLock_);
  for (const auto& job : sensorPipeJobQueue_) {
    if (UNLIKELY(pipemgr_->requestLicenseMgr_->isInInfoSet(
            job.getRequestFd()))) {
      LOGE("invalid request file descriptor release order. Has enqued " JOB_PRI
           ", but requestFd(%d) NOT YET RELEASED ",
           JOB_NUM(job.getJobId()), job.getRequestFd());
      return false;
    }
  }
  return true;
}

/**
 * Attach user pre-allocate kernel working buffer to kernel
 *
 * @param[in] fd:   fd of the kernel working buffer
 * @param[in] size: size of the kernel working buffer
 *
 * @return status code
 */
EPipeMgr PipeStream::attachKernelWorkingBuffer(const int32_t fd,
                                               const uint64_t size) {
  CAM_TRACE_CALL();

  {
    std::lock_guard<std::mutex> _lk(stateLock_);
    if (state_ == State::ACTIVE) {
      LOGE("Engine(%s) attach kernel working buffer fd(%d) size(%lu) during "
           "streaming", engineName_.c_str(), fd, size);
      return EPipeMgr::NO_OPERATION;
    }
  }

  // attach buffer
  struct mtk_cam_internal_mem internalMem = {};

  if (size > 0) {
    internalMem.num = 1;
    internalMem.bufs[0].fd = fd;
    internalMem.bufs[0].length = static_cast<uint32_t>(size);
  } else {
    internalMem.num = 0;
    internalMem.bufs[0].fd = -1;
  }

  struct v4l2_ext_control ext_ctrl {
    .id = V4L2_CID_MTK_CAM_INTERNAL_MEM_CTRL,
    .size = sizeof(internalMem),
    .ptr = &internalMem,
  };

  int32_t status = NSCam::toLiteral(EPipeMgr::NO_ERROR);
  status = pipemgr_->setControl(getEngine(), &ext_ctrl, -1);
  if (status != NSCam::toLiteral(EPipeMgr::NO_ERROR)) {
    LOGE("Engine(%s) attach buffer fd(%d) to kernel fail with size(%lu)",
         engineName_.c_str(), fd, size);
    return EPipeMgr::ERROR;
  }
  bufferFd_.store(fd, std::memory_order_release);

  LOGD("Engine(%s) attach kernel working buffer buffer fd(%d) to kernel "
       "success with size(%lu)",
       engineName_.c_str(), fd, size);

  return EPipeMgr::NO_ERROR;
}

/**
 * De-Attach user pre-allocate kernel working buffer to kernel
 *
 * @param[out] fd: fd of the kernel working buffer
 *
 * @return status code
 */
EPipeMgr PipeStream::detachKernelWorkingBuffer(int32_t& fd) {
  CAM_TRACE_CALL();

  {
    std::lock_guard<std::mutex> _lk(stateLock_);
    if (state_ == State::ACTIVE) {
      LOGE("Engine(%s) de-attach kernel working buffer during streaming",
           engineName_.c_str());
      return EPipeMgr::NO_OPERATION;
    }
  }

  // notify driver to detach buffer
  struct mtk_cam_internal_mem internalMem = {};
  internalMem.bufs[0].fd = -1;

  struct v4l2_ext_control ext_ctrl {
    .id = V4L2_CID_MTK_CAM_INTERNAL_MEM_CTRL,
    .size = sizeof(internalMem),
    .ptr = &internalMem,
  };

  int32_t status = NSCam::toLiteral(EPipeMgr::NO_ERROR);
  status = pipemgr_->setControl(getEngine(), &ext_ctrl, -1);
  if (status != NSCam::toLiteral(EPipeMgr::NO_ERROR)) {
    LOGE("Engine(%s) de-attach kernel working failed", engineName_.c_str());
    return EPipeMgr::ERROR;
  }
  fd = bufferFd_.load(std::memory_order_acquire);
  bufferFd_.store(-1, std::memory_order_release);

  LOGD("Engine(%s) de-attach kernel working buffer fd(%d)",
       engineName_.c_str(), fd);

  return EPipeMgr::NO_ERROR;
}

/**
 * Dequeue a buffer of nodeId
 *
 * @param[in] sensorId: the pipeline with sensor id to dequeue buffer from
 * @param[in] nodeId: DMA video device the buffer belongs to
 * @param[out] timestamp: buffer timestamp
 * @param[out] bad: the buffer is bad or not (incomplete frame)
 * @return status code
 */
int32_t PipeStream::deque(uint32_t sensorId,
                          NodeId nodeId,
                          uint32_t& sequence,
                          uint64_t& timestamp,
                          bool& bad) {
  CAM_TRACE_NAME(!CAM_TRACE_ENABLED()? "" :
      (pipeStreamPrefix_ + __FUNCTION__
       + "(" + std::to_string(nodeId) + ")").c_str());

  auto bufferPool = getBufferPool(nodeId);
  if (UNLIKELY(!bufferPool)) {
    LOGE("get BufferPool failed with sensorId/m2mId(%u) node(%s)", sensorId,
         StringProvider::toString(nodeId).c_str());
    return NSCam::toLiteral(EPipeMgr::ERROR);
  }

  std::shared_ptr<StreamInfo> streamInfo;
  {
    std::lock_guard<std::mutex> _l(bufferPool->streamInfoLock);
    streamInfo = bufferPool->streamInfo;
    if (UNLIKELY(!streamInfo)) {
      LOGE("try to dequeue a buffer from node(%s) that is not configured yet",
        StringProvider::toString(nodeId).c_str());
      return NSCam::toLiteral(EPipeMgr::INVALID_ARGUMENT);
    }
  }

  auto& videoNode(bufferPool->videoNode);
  V4L2Buffer outbuf;

  {
    std::lock_guard<std::mutex> _l(deqLock_);

    std::vector<SharedV4L2Device> devices(1, videoNode);
    V4L2DevicePoller poller(std::move(devices));
    std::pair<int, std::vector<struct pollfd>> pollStatus;
    pollStatus = poller.Poll(2000);

    switch (pollStatus.first) {
      case 0: {
        SensorPipeJob job;
        {
          std::lock_guard<std::mutex> _l(sensorPipeJobQueueLock_);
          if (LIKELY(!sensorPipeJobQueue_.empty()))
            job = sensorPipeJobQueue_.front();  // make a copy
        }
        CAM_TRACE_NAME("timeout");
        LOGE("VideoNodeGrabFrame timeout sensorId/m2mId(%d) nodeId(%d=%s) "
             " engine(%s) " JOB_PRI " requestFd(%d) isReleased(%d)",
          sensorId, nodeId, StringProvider::toString(nodeId).c_str(),
          getEngine()->getName(), JOB_NUM(job.getJobId()), job.getRequestFd(),
          !pipemgr_->requestLicenseMgr_->isInInfoSet(job.getRequestFd()));
        return NSCam::toLiteral(EPipeMgr::TIMEOUT);
      }
      default: {
        const auto& pfd(pollStatus.second[0]);
        if (pfd.revents & POLLIN || pfd.revents & POLLOUT) {
          LOGV("VideoNodeGrabFrame start");
        } else {
          SensorPipeJob job;
          {
            std::lock_guard<std::mutex> _l(sensorPipeJobQueueLock_);
            if (LIKELY(!sensorPipeJobQueue_.empty()))
              job = sensorPipeJobQueue_.front();  // make a copy
          }
          auto tag = "errno(" + std::string(strerror(errno)) + ")";
          CAM_TRACE_NAME(tag.c_str());
          LOGE(
            "VideoNodeGrabFrame errno(%s) sensorId/m2mId(%d) nodeId(%d=%s) "
            "engine(%s) " JOB_PRI " requestFd(%d) revents(0x%x) hasPOLLERR(%s) "
            "isReleased(%d)",
            strerror(errno), sensorId, nodeId,
            StringProvider::toString(nodeId).c_str(), getEngine()->getName(),
            JOB_NUM(job.getJobId()), job.getRequestFd(),
            pfd.revents, (pfd.revents & POLLERR) == POLLERR ? "yes" : "no",
            !pipemgr_->requestLicenseMgr_->isInInfoSet(job.getRequestFd()));
          return NSCam::toLiteral(EPipeMgr::ERROR);
        }
      }
    }

    if (videoNode->GrabFrame(&outbuf) < 0) {
      LOGE("grabFrame failed(%s)", strerror(errno));
      return NSCam::toLiteral(EPipeMgr::ERROR);
    }

    // TODO(unreliable-frame): check bad buffer
    if (outbuf.Flags() & V4L2_BUF_FLAG_ERROR)
      bad = true;
  }

  // transit from QUEUED to FREE
  bufferPool->transitState(outbuf, V4L2Buffer::BufferState::FREE);
  --(bufferPool->inFlightRequestSize);

  const uint64_t sec = outbuf.Timestamp().tv_sec;
  const uint64_t usec = outbuf.Timestamp().tv_usec;
  const uint64_t timestampusec = sec * 1000000 + usec;

  DLOGD(
      "[%d=%s] requestFd(%d) sensorId/m2mId(%d) bufIndex(%d) "
      "inflightReqSize(%zu) streamInfo(0x%" PRIxPTR ") dataoffset(%d)",
      nodeId, StringProvider::toString(nodeId).c_str(),
      outbuf.RequestFd(), sensorId,
      outbuf.Index(),
      bufferPool->inFlightRequestSize.load(std::memory_order_relaxed),
      reinterpret_cast<intptr_t>(streamInfo.get()),
      outbuf.DataOffset(0));

  // debugging purpose, paired with enque()
  if (UNLIKELY(pipemgr_->isBufferDumpEnable() &&
               pipemgr_->isDumpFolderExist()) &&
               (streamInfo->pool.mappedBufPool.size() > 0)) {
    struct media_entity_desc entityDesc;
    auto videoDevEntity = getStream(nodeId);
    CAM_ULOGM_ASSERT(videoDevEntity,
                     "[%d=%s] Get videoDevEntity fail",
                      nodeId, StringProvider::toString(nodeId).c_str());
    videoDevEntity->getEntityDesc(entityDesc);
    const std::string entityName = entityDesc.name;

    pipemgr_->dumpBuffer(entityName, videoNode,
                         streamInfo->pool.mappedBufPool, 0);

    auto& buf = streamInfo->pool.mappedBufPool[0];
    unsigned int size = streamInfo->sizeImage;
    munmap(buf, size);
    streamInfo->pool.mappedBufPool.clear();
  }

  sequence = outbuf.Sequence();

  timestamp = timestampusec;
  return NSCam::toLiteral(EPipeMgr::NO_ERROR);
}

/**
 * Dequeue a buffer without poll()
 *
 * @param[in] sensorId: the pipeline with sensor id to dequeue buffer from
 * @param[in] nodeId: DMA video device the buffer belongs to
 * @param[out] timestamp: buffer timestamp
 * @param[out] bad: the buffer is bad or not (incomplete frame)
 * @return status code
 */
int32_t PipeStream::dequeWithoutPoll(uint32_t sensorId,
                          NodeId nodeId,
                          uint32_t& sequence,
                          uint64_t& timestamp,
                          bool& bad) {
  CAM_TRACE_NAME(!CAM_TRACE_ENABLED()? "" :
      (pipeStreamPrefix_ + __FUNCTION__
       + "(" + std::to_string(nodeId) + ")").c_str());

  auto bufferPool = getBufferPool(nodeId);
  if (UNLIKELY(!bufferPool)) {
    LOGE("get BufferPool failed with sensorId(%u) node(%s)", sensorId,
         StringProvider::toString(nodeId).c_str());
    return NSCam::toLiteral(EPipeMgr::ERROR);
  }

  std::shared_ptr<StreamInfo> streamInfo;
  {
    std::lock_guard<std::mutex> _l(bufferPool->streamInfoLock);
    streamInfo = bufferPool->streamInfo;
    if (UNLIKELY(!streamInfo)) {
      LOGE("try to dequeue a buffer from node(%s) that is not configured yet",
        StringProvider::toString(nodeId).c_str());
      return NSCam::toLiteral(EPipeMgr::INVALID_ARGUMENT);
    }
  }

  auto& videoNode(bufferPool->videoNode);
  V4L2Buffer outbuf;

  {
    std::lock_guard<std::mutex> _l(deqLock_);

    if  (videoNode->GrabFrame(&outbuf) < 0) {
      LOGE("grabFrame failed(%s)", strerror(errno));
      return NSCam::toLiteral(EPipeMgr::ERROR);
    }

    // TODO(unreliable-frame): check bad buffer
    if (outbuf.Flags() & V4L2_BUF_FLAG_ERROR)
      bad = true;
  }

  // transit from QUEUED to FREE
  bufferPool->transitState(outbuf, V4L2Buffer::BufferState::FREE);
  --(bufferPool->inFlightRequestSize);

  const uint64_t sec = outbuf.Timestamp().tv_sec;
  const uint64_t usec = outbuf.Timestamp().tv_usec;
  const uint64_t timestampusec = sec * 1000000 + usec;

  DLOGD(
      "[%d=%s] requestFd(%d) sensorId(%d) bufIndex(%d) inflightReqSize(%zu) "
      "streamInfo(0x%" PRIxPTR ") dataoffset(%d)",
      nodeId, StringProvider::toString(nodeId).c_str(),
      outbuf.RequestFd(), sensorId,
      outbuf.Index(),
      bufferPool->inFlightRequestSize.load(std::memory_order_relaxed),
      reinterpret_cast<intptr_t>(streamInfo.get()),
      outbuf.DataOffset(0));

  // debugging purpose, paired with enque()
  if (UNLIKELY(pipemgr_->isBufferDumpEnable() &&
               pipemgr_->isDumpFolderExist()) &&
               (streamInfo->pool.mappedBufPool.size() > 0)) {
    struct media_entity_desc entityDesc;
    auto videoDevEntity = getStream(nodeId);
    CAM_ULOGM_ASSERT(videoDevEntity,
                     "[%d=%s] Get videoDevEntity fail",
                      nodeId, StringProvider::toString(nodeId).c_str());
    videoDevEntity->getEntityDesc(entityDesc);
    const std::string entityName = entityDesc.name;

    pipemgr_->dumpBuffer(entityName, videoNode,
                         streamInfo->pool.mappedBufPool, 0);

    auto& buf = streamInfo->pool.mappedBufPool[0];
    unsigned int size = streamInfo->sizeImage;
    munmap(buf, size);
    streamInfo->pool.mappedBufPool.clear();
  }

  sequence = outbuf.Sequence();

  timestamp = timestampusec;
  return NSCam::toLiteral(EPipeMgr::NO_ERROR);
}

/**
 *  Get the pipeline schema
 *
 * @return pipeline scheme of the ISensorPipe implementation
 */
uint32_t PipeStream::getPipelineSchema() const {
  return pipelineSchema_.load(std::memory_order_acquire);
}

/**
 *  Set the pipeline schema
 *
 * @param[in] pipelineSchema pipeline scheme of the ISensorPipe implementation
 */
void PipeStream::setPipelineSchema(uint32_t pipelineSchema) {
  pipelineSchema_.store(pipelineSchema, std::memory_order_release);
}

/**
 * Get the HDR timestamp info
 *
 * @param[in] engine: engine media entity
 * @param[out] hdrTimeStamp: HDR exposure timestamp for boot and mono
 * @return: status code
 */
int32_t PipeStream::getHDRtimestampinfo(
    struct mtk_cam_hdr_timestamp_info &hdrTimeStamp) {

  if (UNLIKELY(engineType_ != EngineType::RAW)) {
    LOGW("%s() only supports RAW engine, please check it", __FUNCTION__);
    return NSCam::toLiteral(EPipeMgr::NO_ERROR);
  }

  int32_t status = NSCam::toLiteral(EPipeMgr::NO_ERROR);
  struct v4l2_ext_control ext_ctrl;

  memset(&ext_ctrl, 0, sizeof(ext_ctrl));
  ext_ctrl.id = V4L2_CID_MTK_CAM_CAMSYS_HDR_TIMESTAMP;
  ext_ctrl.size = sizeof(hdrTimeStamp);
  ext_ctrl.ptr = &hdrTimeStamp;

  status = pipemgr_->getControl(getEngine(), &ext_ctrl);
  if (status != NSCam::toLiteral(EPipeMgr::NO_ERROR)) {
    LOGE("fail to get HDR exposure timestamp info");
    return status;
  }

  hdrTimeStamp =
    *reinterpret_cast<struct mtk_cam_hdr_timestamp_info*>(ext_ctrl.ptr);
  DLOGD("getHDRtimestampinfo(B/M) le:%lld/%lld,ne:%lld/%lld,se:%lld/%lld",
    hdrTimeStamp.le, hdrTimeStamp.le_mono,
    hdrTimeStamp.ne, hdrTimeStamp.ne_mono,
    hdrTimeStamp.se, hdrTimeStamp.se_mono);

  return NSCam::toLiteral(EPipeMgr::NO_ERROR);
}

void PipeStream::appendEventAvailableListener(
  std::unique_ptr<EventAvailableListener>&& listener) {
  std::lock_guard<std::mutex> _l(eventListenerListLock_);

  LOGD("engineId(%d) type(%s) append sensorId(%d)'s listener(0x%" PRIxPTR ")",
    engineId_, StringProvider::toString(engineType_).c_str(),
    listener->getId(), reinterpret_cast<intptr_t>(listener.get()));
  availableEnqueId_.store(listener->getId(), std::memory_order_release);
  eventListenerList_.push_back(std::move(listener));
}

void PipeStream::removeEventAvailableListener() {
  std::lock_guard<std::mutex> _l(eventListenerListLock_);

  if (eventListenerList_.empty())
    return;

  LOGD("engineId(%d) type(%s) remove sensorId(%d)'s listener(0x%" PRIxPTR ")",
    engineId_, StringProvider::toString(engineType_).c_str(),
    eventListenerList_.front()->getId(),
    reinterpret_cast<intptr_t>(eventListenerList_.front().get()));
  eventListenerList_.pop_front();
}

std::pair<std::vector<pipemgr::isp7::NodeId>, std::vector<SharedV4L2Device>>
PipeStream::getInflightVideoNodesByNodeId(
  const std::vector<pipemgr::isp7::NodeId>& nodeIdList, bool needOutput) const {
  std::shared_lock<std::shared_mutex> _l(bufferPoolLock_);

  std::vector<pipemgr::isp7::NodeId> nodeIds;
  std::vector<SharedV4L2Device> devices;

  for (auto& [nodeId, pool] : bufferPool_) {
    // skip node if having no inflight request
    if (!pool->hasInflightRequest())
      continue;

    // skip video output device if no need
    if (!needOutput && v4l2_type_is_output(pool->videoNode->GetBufferType()))
      continue;

    auto search = std::find(nodeIdList.begin(), nodeIdList.end(), nodeId);
    if (search != nodeIdList.end()) {
      nodeIds.push_back(nodeId);
      devices.push_back(pool->videoNode);
    }
  }

  return { std::move(nodeIds), std::move(devices) };
}

std::vector<pipemgr::isp7::NodeId> PipeStream::getInflightVideoNodesBySensorId(
  isp7::SensorId sensorId,
  const std::vector<std::pair<NodeId, ChannelId>>& nodeIdList) const {
  // NOTE: since an inflight video node may exist among jobs,
  // use std::unordered_set to ensure a set of unique video node ID
  std::unordered_set<pipemgr::isp7::NodeId> result;

  std::lock_guard<std::mutex> _l(sensorPipeJobQueueLock_);
  for (const auto& job : sensorPipeJobQueue_) {
    // skip job if not belonging to sensorId
    if (job.sensorId_ != sensorId)
      continue;

    // NOTE: since a job with batch mode contains multiple same node id,
    // only check the first one's buffer state
    auto lastNodeId = NodeId::NODE_ID_UNKNOWN;
    for (const auto& data : job.node_data) {
      for (const auto& [nodeId, channelId] : nodeIdList) {
        // skip job if not equal to nodeId, channelId or
        // buffer state is not undone
        if ((data.id == lastNodeId) ||
            (data.id != nodeId) || (data.channelId != channelId) ||
            (data.frame_done != BufferState::FRAME_UNDONE))
          continue;

        result.insert(nodeId);
      }

      lastNodeId = data.id;
    }
  }

  return std::vector<pipemgr::isp7::NodeId>(result.begin(), result.end());
}

std::vector<pipemgr::isp7::NodeId> PipeStream::getInflightVideoNodesByRawPipeId(
  const uint32_t rawPipeId,
  const std::vector<std::pair<NodeId, ChannelId>>& nodeIdList) const {
  // NOTE: since an inflight video node may exist among jobs,
  // use std::unordered_set to ensure a set of unique video node ID
  std::unordered_set<pipemgr::isp7::NodeId> result;

  std::lock_guard<std::mutex> _l(rawPipeJobQueueLock_);
  for (const auto& job : rawPipeJobQueue_) {
    // skip job if not belonging to sensorId
    if (job.rawpipeid_ != rawPipeId)
      continue;

    // NOTE: since a job with batch mode contains multiple same node id,
    // only check the first one's buffer state
    auto lastNodeId = NodeId::NODE_ID_UNKNOWN;
    for (const auto& data : job.node_data) {
      for (const auto& [nodeId, channelId] : nodeIdList) {
        // skip job if not equal to nodeId, channelId or
        // buffer state is not undone
        if ((data.id == lastNodeId) ||
            (data.id != nodeId) || (data.channelId != channelId) ||
            (data.frame_done != BufferState::FRAME_UNDONE))
          continue;

        result.insert(nodeId);
      }

      lastNodeId = data.id;
    }
  }

  return std::vector<pipemgr::isp7::NodeId>(result.begin(), result.end());
}

std::unordered_map<pipemgr::isp7::NodeId, std::pair<int64_t, int32_t>>
  PipeStream::getInflightNodeIdsBySensorId(isp7::SensorId sensorId) const {
  // NOTE: since an inflight video node may exist among jobs,
  // use std::unordered_set to ensure a set of unique video node ID
  std::unordered_map<pipemgr::isp7::NodeId, std::pair<int64_t, int32_t>> result;

  std::lock_guard<std::mutex> _l(sensorPipeJobQueueLock_);
  for (const auto& job : sensorPipeJobQueue_) {
    // skip job if not belonging to sensorId
    if (job.sensorId_ != sensorId)
      continue;

    // NOTE: since a job with batch mode contains multiple same node id,
    // only check the first one's buffer state
    auto nodeId = NodeId::NODE_ID_UNKNOWN;
    for (const auto& data : job.node_data) {
      if ((data.id == nodeId) ||
          (data.frame_done != BufferState::FRAME_UNDONE))
        continue;
      result.insert({data.id, {job.getJobId(), job.getRequestFd()}});
    }
  }
  return result;
}

std::unordered_map<pipemgr::isp7::NodeId, std::pair<int64_t, int32_t>>
  PipeStream::getInflightNodeIdsByRawPipeId(const uint32_t rawPipeId) const {
  // NOTE: since an inflight video node may exist among jobs,
  // use std::unordered_set to ensure a set of unique video node ID
  std::unordered_map<pipemgr::isp7::NodeId, std::pair<int64_t, int32_t>> result;

  std::lock_guard<std::mutex> _l(rawPipeJobQueueLock_);
  for (const auto& job : rawPipeJobQueue_) {
    // skip job if not belonging to sensorId
    if (job.rawpipeid_ != rawPipeId)
      continue;

    // NOTE: since a job with batch mode contains multiple same node id,
    // only check the first one's buffer state
    auto nodeId = NodeId::NODE_ID_UNKNOWN;
    for (const auto& data : job.node_data) {
      if ((data.id == nodeId) ||
          (data.frame_done != BufferState::FRAME_UNDONE))
        continue;
      result.insert({data.id, {job.getJobId(), job.getRequestFd()}});
    }
  }
  return result;
}

void PipeStream::startEventLoop() {
  CAM_TRACE_CALL();
  // NOTE: V4L2 event is propelled by RAW or CAMSV hardware engine
  if ((engineType_ == EngineType::RAW) || (engineType_ == EngineType::CAMSV))
    eventThread_ = std::thread([this]() { eventLoop(); });
}

void PipeStream::stopEventLoop() {
  CAM_TRACE_CALL();
  if (eventThread_.joinable())
    eventThread_.join();
}

/**
 * Event polling thread
 *
 * Wait for next event until cancel.
 *
 * @return status code
 */
void PipeStream::eventLoop() {
  // set thread scheduling policy to SCHED_FIFO and priority to max (99)
  {
    const auto tid = syscall(SYS_gettid);
    const struct sched_param param {
      .sched_priority = ::sched_get_priority_max(SCHED_FIFO) };
    LOGD("valid priority range of SCHED_FIFO: %d - %d",
      sched_get_priority_min(SCHED_FIFO),
      sched_get_priority_max(SCHED_FIFO));

    if (LIKELY(::sched_setscheduler(0, SCHED_FIFO, &param) == 0)) {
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
  }

  // set thread name
  std::stringstream threadName;
  const std::string engineType(StringProvider::toString(engineType_));
  threadName << "PipeMgr.PS." << engineType << engineId_;
  pthread_setname_np(pthread_self(), threadName.str().c_str());
  LOGD("threadName(%s)", threadName.str().c_str());
  mtkcam_perfctrl_set_affinity();

  auto engine = getEngine();
  std::shared_ptr<V4L2Device> subdevice;
  engine->getDevice(subdevice);

  char timeString[256];
  struct pollfd pfd = {0, 0, 0};
  struct v4l2_event event = {};

  eventLooping_.store(true, std::memory_order_release);

  // for systrace
  int32_t lastSof = -1;
  CAM_TRACE_FMT_BEGIN("Last_SOF#(%d)", lastSof);

  // TODO(MTK): add stream on check
  // while (eventLooping_.load(std::memory_order_acquire) &&
  //        (state_ == STREAM_ON ||
  //         state_ == STREAM_ON_WITH_FRAME)) {
  std::vector<SharedV4L2Device> devices;
  devices.push_back(subdevice);
  V4L2DeviceEPoller poller(std::move(devices));
  while (eventLooping_.load(std::memory_order_acquire)) {
    auto pollStatus = poller.Poll(500);
    const auto& pfd(pollStatus.second[0]);
    switch (pollStatus.first) {
      case 0: {
        LOGD("engineId(%d) type(%s) deqevent timeout",
          engineId_, engineType.c_str());
        break;
      }
      case -1: {
        LOGD("engineId(%d) type(%s) deqevent errno(0x%x)",
          engineId_, engineType.c_str(), errno);
        break;
      }
      default: {
        int32_t status = NSCam::toLiteral(EPipeMgr::NO_ERROR);

        if (pfd.events & POLLPRI) {
          status = subdevice->DequeueEvent(&event);
          if (status != NSCam::toLiteral(EPipeMgr::NO_ERROR)) {
            LOGE("engineId(%d) type(%s) status(%d)",
              engineId_, engineType.c_str(), status);
          }

          constexpr uint64_t kOneSecondInNano = 1 * 1000 * 1000 * 1000;

          switch (event.type) {
            case V4L2_EVENT_FRAME_SYNC:
            {
              lastSof = event.sequence;
              CAM_TRACE_FMT_END();  // end of previous Last_SOF
              CAM_TRACE_FMT_BEGIN("SOF:v4l2(%d)hw(%d)",
                                  lastSof, event.u.frame_sync.frame_sequence);

              DLOGD("engineId(%d) type(%s) V4L2_EVENT_FRAME_SYNC "
                "frame_number(%u) %s event.timestamp(%" PRIu64 ")ns",
                engineId_, engineType.c_str(),
                event.u.frame_sync.frame_sequence,
                pipemgr_->CurrentTime(timeString),
                event.timestamp.tv_sec * kOneSecondInNano +
                event.timestamp.tv_nsec);

              std::lock_guard<std::mutex> _l(eventListenerListLock_);
              if (!eventListenerList_.empty()) {
                SofEvent data(
                  event.sequence,
                  event.u.frame_sync.frame_sequence,
                  event.timestamp.tv_sec * kOneSecondInNano +
                  event.timestamp.tv_nsec,
                  event.u.frame_sync.frame_sequence);
                eventListenerList_.front()->onFrameSync(data);
              }
            }
            break;
            case V4L2_EVENT_EOS:
            {
              CAM_TRACE_NAME("eos");
              LOGD("engineId(%d) type(%s) V4L2_EVENT_EOS",
                engineId_, engineType.c_str());

              pipemgr_->unsubscribeAllEvents(*this);

              eventLooping_.store(false, std::memory_order_release);

              std::lock_guard<std::mutex> _l(eventListenerListLock_);
              if (!eventListenerList_.empty())
                eventListenerList_.front()->onEndOfStream();
            }
            break;
            case V4L2_EVENT_ESD_RECOVERY:
            {
              CAM_TRACE_NAME("esd_recovery");
              LOGD("engineId(%d) type(%s) V4L2_EVENT_ESD_RECOVERY",
                engineId_, engineType.c_str());

              std::lock_guard<std::mutex> _l(eventListenerListLock_);
              if (!eventListenerList_.empty())
                eventListenerList_.front()->onEsdRecovery();
            }
            break;
            case V4L2_EVENT_REQUEST_SENSOR_TRIGGER:
            {
              CAM_TRACE_NAME("sensor_trigger");
              LOGD("engineId(%d) type(%s) V4L2_EVENT_REQUEST_SENSOR_TRIGGER",
                engineId_, engineType.c_str());

              struct mtk_cam_event_sensor_trigger sensorTriggerEvent;
              ::memcpy(&sensorTriggerEvent, event.u.data, sizeof(event.u.data));

              std::lock_guard<std::mutex> _l(eventListenerListLock_);
              if (!eventListenerList_.empty())
                eventListenerList_.front()->onSensorTriggered(
                  sensorTriggerEvent);
            }
            break;
            case V4L2_EVENT_EXTISP_CAMSYS_READY:
            {
              CAM_TRACE_NAME("extisp_camsys_ready");
              LOGD("engineId(%d) type(%s) V4L2_EVENT_EXTISP_CAMSYS_READY",
                engineId_, engineType.c_str());

              std::lock_guard<std::mutex> _l(eventListenerListLock_);
              if (!eventListenerList_.empty())
                eventListenerList_.front()->onExtIspCamsysReady();
            }
            break;
            case V4L2_EVENT_REQUEST_DRAINED:
            {
              LOGD("engineId(%d) type(%s) V4L2_EVENT_REQUEST_DRAINED %s",
                engineId_, engineType.c_str(),
                pipemgr_->CurrentTime(timeString));

              const uint64_t timestamp =
                event.timestamp.tv_sec * kOneSecondInNano +
                event.timestamp.tv_nsec;

              std::lock_guard<std::mutex> _l(eventListenerListLock_);
              if (!eventListenerList_.empty())
                eventListenerList_.front()->onRequestDrained(timestamp);
            }
            break;
            case V4L2_EVENT_REQUEST_DUMPED:
            {
              // kernel may trigger V4L2_EVENT_REQUEST_DUMPED at any time after
              // enque requestFd released (camsys finish composing command)
              // instread of frame done completed
              std::lock_guard<std::mutex> _l(eventListenerListLock_);
              if (!eventListenerList_.empty() &&
                  pipemgr_->isEnableBufferDump(getEngineType()))
                eventListenerList_.front()->onRequestDumped(event.u.frame_sync);
            }
            break;
            case V4L2_EVENT_ERROR:
            {
              // something wrong at driver
              char msg[sizeof(event.u.data)];
              memcpy(msg, &event.u.data, sizeof(event.u.data));
              LOGE("V4L2_EVENT_ERROR(%s)", msg);
              pipemgr_->hasErrorRaised_.store(true, std::memory_order_release);
              ::sleep(10);
              if (std::raise(SIGKILL) != 0)
                LOGE("SIGKILL fail, std::raise return non-zero");
            }
            break;
            default:
            break;
          }
        } else {
          LOGW("engineId(%d) type(%s) no POLLPRI found",
            engineId_, engineType.c_str());
        }
      }
    }
  }
  CAM_TRACE_FMT_END();  // end of Last_SOF

  // exit event loop
  LOGD("engineId(%d) type(%s) exits event loop", engineId_, engineType.c_str());
}

void PipeStream::dump() const {
  std::stringstream debugMsg;

  auto toString = [&](int64_t jobId) -> std::string {
    std::stringstream msg;
    msg << "jobId(" <<
       static_cast<int32_t>(static_cast<uint64_t>(jobId) & 0xffffffff) <<
       ")_(" << static_cast<int32_t>(
                (static_cast<uint64_t>(jobId) & 0xffffffff00000000) >> 32) <<
       "|" << static_cast<int32_t>(static_cast<uint64_t>(jobId) & 0xffffffff) <<
       ")";
    return msg.str();
  };

  {
    std::lock_guard<std::mutex> _l(sensorPipeJobQueueLock_);
    for (const auto& job : sensorPipeJobQueue_) {
      debugMsg <<
        "sensorid(" << job.sensorId_ << ") " <<
        toString(job.getJobId()) << " " <<
        "requestFd(" << job.getRequestFd() << ") " <<
        "isReleased(" <<
        !pipemgr_->requestLicenseMgr_->isInInfoSet(job.getRequestFd()) <<
        ") | ";

      debugMsg << "nodeIds(";
      for (const auto& data : job.node_data) {
        debugMsg << " " << data.channelId << ":" << data.id << "(" <<
          StringProvider::toString(data.frame_done) << ")";
      }
      debugMsg << " ) | ";
    }
  }

  {
    std::lock_guard<std::mutex> _l(rawPipeJobQueueLock_);
    for (const auto& job : rawPipeJobQueue_) {
      debugMsg <<
        "rawPipeid(" << job.rawpipeid_ << ") " <<
        toString(job.getJobId()) << " " <<
        "requestFd(" << job.getRequestFd() << ") " <<
        "isReleased(" <<
        !pipemgr_->requestLicenseMgr_->isInInfoSet(job.getRequestFd()) <<
        ") | ";

      debugMsg << "nodeIds(";
      for (const auto& data : job.node_data) {
        debugMsg << " " << data.channelId << ":" << data.id << "(" <<
          StringProvider::toString(data.frame_done) << ")";
      }
      debugMsg << " ) | ";
    }
  }

  LOGD("%s", debugMsg.str().c_str());
}

/**
 * Reset raw hardware engine frame counter to value
 *
 * @param[in] value a valid value's range is from 0 to 100.
 * It is reserved for future use and has no effect for now.
 *
 */
EPipeMgr PipeStream::resetViewfinder(int32_t value) {
  CAM_TRACE_CALL();

  CAM_ULOGM_ASSERT(LIKELY(engineType_ == EngineType::RAW),
    "%s() only supports RAW engine, please check it", __FUNCTION__);

  CAM_ULOGM_ASSERT((getPipelineSchema() & PipelineSchema::EXTERNAL_ISP) ==
    PipelineSchema::EXTERNAL_ISP,
    "%s() only supports externalISP, please check it", __FUNCTION__);

  if (value < 0 || value > 100) {
    LOGE("invalid value(%d), its range is from 0 to 100", value);
    return EPipeMgr::ERROR;
  }

  // NOTE: V4L2_CID_MTK_CAM_CAMSYS_VF_RESET needs immediate control since
  // it is invoked when ESD event occurs
  SensorControl control {
      .id = V4L2_CID_MTK_CAM_CAMSYS_VF_RESET,
      .value = value,
      .request_fd = -1,
  };

  auto status = pipemgr_->setControl(getEngine(), control, false, true, false);
  if (status != NSCam::toLiteral(EPipeMgr::NO_ERROR)) {
    LOGE("reset viewfinder failed(%d:%s)", status, strerror(errno));
    return EPipeMgr::ERROR;
  }

  return EPipeMgr::NO_ERROR;
}

void PipeStream::cleanBufferPoolCache(uint64_t nodeIds) {
  std::shared_lock _l(bufferPoolLock_);
  for (auto& [nodeId, pool] : bufferPool_)
    if ((nodeIds & (1UL << nodeId)) && pool)
      pool->resetCacheMap();
}

void PipeStream::getInflightInfosBySensorId(
  isp7::SensorId sensorId, JobInfoArray& inflightMap) const {
  std::lock_guard<std::mutex> _l(sensorPipeJobQueueLock_);
  for (const auto& job : sensorPipeJobQueue_) {
    // skip job if not belonging to sensorId
    if (job.sensorId_ != sensorId)
      continue;

    for (const auto& data : job.node_data) {
      if (data.frame_done != BufferState::FRAME_UNDONE)
        continue;
      auto& p = inflightMap[data.id][data.channelId];
      if (!p.second) {  // not filled yet [TODO] Refine fd is not 0 assumption.
        p.first = job.getJobId();
        p.second = job.getRequestFd();
      }
    }
  }
}

void PipeStream::getInflightInfosByRawPipeId(
  const uint32_t rawPipeId, JobInfoArray& inflightMap) const {
  std::lock_guard<std::mutex> _l(rawPipeJobQueueLock_);
  for (const auto& job : rawPipeJobQueue_) {
    // skip job if not belonging to sensorId
    if (job.rawpipeid_ != rawPipeId)
      continue;

    for (const auto& data : job.node_data) {
      if (data.frame_done != BufferState::FRAME_UNDONE)
        continue;
      auto& p = inflightMap[data.id][data.channelId];
      if (!p.second) {  // not filled yet [TODO] Refine fd is not 0 assumption.
        p.first = job.getJobId();
        p.second = job.getRequestFd();
      }
    }
  }
}

void PipeStream::getInflightVideoNodesByJobInfo(
  const JobInfoArray& inflightMap, const ChannelId chId,
  std::vector<pipemgr::isp7::NodeId>& nodeIds,
  std::vector<SharedV4L2Device>& devices,
  std::vector<ChannelId>& chIds) const {
  std::shared_lock _l(bufferPoolLock_);
  for (const auto& [nodeId, pool] : bufferPool_) {
    // skip node if having no inflight request
    if (!pool || !pool->hasInflightRequest())
      continue;

    if (inflightMap[nodeId][chId].second) {
      nodeIds.push_back(nodeId);
      devices.push_back(pool->videoNode);
      chIds.push_back(chId);
    }
  }
}

}  // namespace isp7
}  // namespace pipemgr
}  // namespace camsys
}  // namespace NSCam
