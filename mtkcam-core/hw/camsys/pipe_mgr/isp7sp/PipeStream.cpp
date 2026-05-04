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
#include <video/mtk_camera-v4l2-controls-7sp.h>

#include <internal/mtkcam-core/hw/camsys/pipe_mgr/isp7sp/PipeMgr.h>
#include <internal/mtkcam-core/hw/camsys/pipe_mgr/isp7sp/PipeStream.h>
#include <internal/mtkcam-core/hw/camsys/pipe_mgr/isp7sp/RequestLicenseMgr.h>
#include <internal/mtkcam-core/hw/camsys/pipe_mgr/isp7sp/StringProvider.h>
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
    case EntityId::PURE_RAW_OUTPUT:
      return isp7::NodeId::NODE_ID_PURE_RAW;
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
    case isp7::NodeId::NODE_ID_PURE_RAW:
      return EntityId::PURE_RAW_OUTPUT;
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
      {pipemgr_->kDefs_.pure_raw_sink_suffix, EntityId::PURE_RAW_OUTPUT},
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
    // stream: pure raw output
    case NODE_ID_PURE_RAW:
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
 *
 * @param[in]
 */
std::shared_ptr<V4L2BufferPool> PipeStream::getBufferPool(isp7::NodeId nodeId) {
  if (UNLIKELY(nodeId <= isp7::NodeId::NODE_ID_UNKNOWN ||
               nodeId >= NODE_ID_MAX)) {
    LOGE("invalid NodeId(%s)", StringProvider::toString(nodeId).c_str());
    return nullptr;
  }

  // find the target buffer pool
  auto search = bufferPool_.find(nodeId);
  // return if found
  if (search != bufferPool_.end()) {
    return search->second;
  }
  return nullptr;
}

/**
 * Create sensor stream node buffer pool.
 *
 */
void PipeStream::createBufferPool() {
  // only need to create once when pipeStream is starting from INIT state.
  if (isState(State::INIT)) {
    for (const auto& [entityId, entity] : camsysPipelineSet_) {
      const std::string_view engineName(getEngine()->getName());
      const std::string_view entityName(entity->getName());
      if (engineName == entityName)  // since subdevice has no video buffer
        continue;

      const auto nodeId = toNodeId(entityId);
      auto[it, success] = bufferPool_.try_emplace(
          nodeId, std::move(std::make_shared<V4L2BufferPool>()));
      CAM_ULOGM_ASSERT(success,
                       "add buffer pool failed for nodeId(%d)", nodeId);
    }
  }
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
                          BufFdArray& bufFd,
                          uint32_t& bufIdx,
                          SyncCache syncCache) {
  CAM_TRACE_NAME_FMT(CAM_TRACE_ENABLED(), "%s%s(%d)",
    pipeStreamPrefix_.c_str(), __FUNCTION__, nodeId);

  // return error if buffer pool is invalid
  auto bufferPool = getBufferPool(nodeId);
  CAM_ULOGM_ASSERT(bufferPool,
                   "[%s] get BufferPool failed with sensorId(%u) node(%s=%d)",
                   getEngine()->getName(), sensorId,
                   StringProvider::toString(nodeId).c_str(), nodeId);

  auto& videoNode(bufferPool->videoNode);

  // debugging purpose, paired with deque()
  if (UNLIKELY(pipemgr_->isBufferDumpEnable() &&
               pipemgr_->isDumpFolderExist())) {
    std::lock_guard<std::mutex> _l(bufferPool->streamInfoLock);
    const unsigned int size = bufferPool->streamInfo->sizeImage;
    if (size > 0) {
      int prot = PROT_READ | PROT_WRITE;
      int map_flags = MAP_SHARED;
      void *ptr = mmap64(NULL, size, prot, map_flags, bufFd[0], 0);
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
      LOGE("[%d=%s] requestFd(%d) sensorId(%d) bufFd{%d/%d/%d} " \
      "bufPoolSize(%zu): " \
      "invalid buffer pool size, please configure pipeline" \
      "before enqueuing buffer",
      nodeId, StringProvider::toString(nodeId).c_str(),
      requestFd, sensorId, bufFd[0], bufFd[1], bufFd[2], bufferPoolSize);

      return NSCam::toLiteral(EPipeMgr::ERROR);
  }

  auto buffer(bufferPool->getV4L2Buffer(bufFd));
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

  const auto dummyFd = pipemgr_->fetchDummyBuffer(nodeId);
  if (dummyFd == -1) {                  // no multi-fd supported
    for (int i = 0; i < buffer.NumPlane(); ++i)
      buffer.SetFd(bufFd[0], i);
  } else {                              // has multi-fd supported
    int i = 0;
    for (const auto& ele : bufFd) {     // fill in real fd first
      if (ele == -1)
        break;
      buffer.SetFd(ele, i++);
    }
    for (; i < buffer.NumPlane(); ++i)  // padding the rest with dummy fd
      buffer.SetFd(dummyFd, i);
  }

  DLOGD(
      "[%d=%s] requestFd(%d) sensorId(%d) bufFd{%d/%d/%d} "
      "bufPoolSize(%zu) bufIndex(%d) inflightReqSize(%zu) "
      "bufType(%d) bufFlag(0x%08x) v4l2_buffer{%s}",
      nodeId, StringProvider::toString(nodeId).c_str(), requestFd, sensorId,
      bufFd[0], bufFd[1], bufFd[2], bufferPoolSize, buffer.Index(),
      bufferPool->inFlightRequestSize.load(std::memory_order_relaxed),
      buffer.Type(), buffer.Flags(), buffer.Msg().c_str());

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
 * @return status code: EPipeMgr::NO_ERROR means normal, otherwise means error
 */
EPipeMgr PipeStream::registerJob(const SensorPipeJob& job) {
  std::lock_guard<std::mutex> _l(sensorPipeJobQueueLock_);
  sensorPipeJobQueue_.push_back(job);
  sensorPipeJobQueueCv_.notify_one();
  return EPipeMgr::NO_ERROR;
}

/**
 * Register a rawPipe job for tracking.
 *
 * @param[in] job: Job descriptor for a frame which can include multiple
 *                  DMA information.
 * @return status code: EPipeMgr::NO_ERROR means normal, otherwise means error
 */
EPipeMgr PipeStream::registerRawPipeJob(const RawPipeJob& job) {
  std::lock_guard<std::mutex> _l(rawPipeJobQueueLock_);
  rawPipeJobQueue_.push_back(job);
  rawPipeJobQueueCv_.notify_one();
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

bool PipeStream::hasJob(isp7::SensorId sensorId) const {
  std::lock_guard<std::mutex> _l(sensorPipeJobQueueLock_);
  for (const SensorPipeJob& job : sensorPipeJobQueue_) {
    if (job.sensorId_ == sensorId)
      return true;
  }
  return false;
}

bool PipeStream::hasRawPipeJob(const uint32_t rawPipeId) const {
  std::lock_guard<std::mutex> _l(rawPipeJobQueueLock_);
  for (const RawPipeJob& job : rawPipeJobQueue_) {
    if (job.rawpipeid_ == rawPipeId)
      return true;
  }
  return false;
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

void PipeStream::waitForJob(isp7::SensorId sensorId) {
  CAM_TRACE_NAME_FMT(CAM_TRACE_ENABLED(), "%s%s",
    pipeStreamPrefix_.c_str(), __FUNCTION__);

  std::unique_lock<std::mutex> _l(sensorPipeJobQueueLock_);
  sensorPipeJobQueueCv_.wait(_l, [this, &sensorId] {
    return (!sensorPipeJobQueue_.empty() &&
            sensorPipeJobQueue_.front().sensorId_ == sensorId) ||
            !isActive() ||
            find(exitWaitForJobId_.begin(), exitWaitForJobId_.end(),
                  sensorId) != exitWaitForJobId_.end();
  });

  // reset exitWaitForJobId_ for only use once within one sensorid
  std::vector<isp7::SensorId>::iterator itor = find(exitWaitForJobId_.begin(),
                                                    exitWaitForJobId_.end(),
                                                    sensorId);
  if (itor != exitWaitForJobId_.end())
    exitWaitForJobId_.erase(itor);
}

void PipeStream::notifyForJob(isp7::SensorId sensorId) {
  {
    std::lock_guard<std::mutex> _l(sensorPipeJobQueueLock_);
    exitWaitForJobId_.push_back(sensorId);
  }
  sensorPipeJobQueueCv_.notify_all();
}

void PipeStream::waitForRawPipeJob(const uint32_t rawPipeId) {
  CAM_TRACE_NAME_FMT(CAM_TRACE_ENABLED(), "%s%s",
    pipeStreamPrefix_.c_str(), __FUNCTION__);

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
 * Get current kernel working buffer FD
 */
int32_t PipeStream::getKernelWorkingBufferFd() const {
  return bufferFd_.load(std::memory_order_acquire);
}

/**
 * Update kernel working buffer fd to camsys.
 *
 * @param[in] newBuffer: new working buffer for camsys
 */
EPipeMgr PipeStream::updateKernelWorkingBuffer(
    const std::shared_ptr<mcam::IImageBuffer>& newBuffer,
    int32_t requestFd) {
  const int32_t fd = newBuffer ? newBuffer->getFD() : -1;
  const uint32_t size = newBuffer ?
    static_cast<uint32_t>(newBuffer->getBufStridesInBytes(0)) : 0;

  struct mtk_cam_internal_mem internalMem = {};

  internalMem.num = (fd != -1 ? 1 : 0);
  internalMem.bufs[0].fd = fd;
  internalMem.bufs[0].length = size;

  struct v4l2_ext_control ext_ctrl {
    .id = V4L2_CID_MTK_CAM_INTERNAL_MEM_CTRL,
    .size = sizeof(internalMem),
    .ptr = &internalMem,
  };

  int32_t status = NSCam::toLiteral(EPipeMgr::NO_ERROR);
  status = pipemgr_->setControl(getEngine(), &ext_ctrl, requestFd);
  if (status != NSCam::toLiteral(EPipeMgr::NO_ERROR)) {
    LOGE("Engine(%s) update buffer fd(%d) to kernel fail with size(%u)",
          engineName_.c_str(), fd, size);
    return EPipeMgr::ERROR;
  }
  bufferFd_.store(fd, std::memory_order_release);

  LOGD("Engine(%s) update working buffer buffer fd(%d) to kernel "
       "success with size(%u), requestFd(%d)",
       engineName_.c_str(), fd, size, requestFd);

  return EPipeMgr::NO_ERROR;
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
  CAM_TRACE_NAME_FMT(CAM_TRACE_ENABLED(), "%s%s(%d)",
    pipeStreamPrefix_.c_str(), __FUNCTION__, nodeId);

  auto bufferPool = getBufferPool(nodeId);
  CAM_ULOGM_ASSERT(bufferPool,
                   "[%s] get BufferPool failed with sensorId(%u) node(%s=%d)",
                   getEngine()->getName(), sensorId,
                   StringProvider::toString(nodeId).c_str(), nodeId);

  std::shared_ptr<StreamInfo> streamInfo;
  {
    std::lock_guard<std::mutex> _l(bufferPool->streamInfoLock);
    streamInfo = bufferPool->streamInfo;
    if (UNLIKELY(!streamInfo)) {
      LOGE("[%s] try to dequeue a buffer from node(%s=%d) with sensorId(%u), "
           "that is not configured yet", getEngine()->getName(),
           StringProvider::toString(nodeId).c_str(), nodeId, sensorId);
      return NSCam::toLiteral(EPipeMgr::INVALID_ARGUMENT);
    }
  }

  auto& videoNode(bufferPool->videoNode);
  V4L2Buffer outbuf;

  {
    std::lock_guard<std::mutex> _l(deqLock_);

    if (UNLIKELY(videoNode->GrabFrame(&outbuf) < 0)) {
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
                         streamInfo->pool.mappedBufPool, 0,
                         outbuf.RequestFd());

    auto& buf = streamInfo->pool.mappedBufPool[0];
    unsigned int size = streamInfo->sizeImage;
    if (UNLIKELY(munmap(buf, size) != 0))
      LOGE("munmap fail");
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

  [[maybe_unused]] auto ret = memset(&ext_ctrl, 0, sizeof(ext_ctrl));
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
  if (UNLIKELY(pthread_setname_np(pthread_self(),
                                  threadName.str().c_str()) != 0))
    LOGE("pthread_setname_np fail");
  LOGD("threadName(%s)", threadName.str().c_str());
  mtkcam_perfctrl_set_affinity();

  auto engine = getEngine();
  std::shared_ptr<V4L2Device> subdevice;
  engine->getDevice(subdevice);

  char timeString[256];
  struct v4l2_event event = {};

  eventLooping_.store(true, std::memory_order_release);
  __u32 sequenceCountbase = 0;

  // for systrace
  bool isWaiting = false;
  CAM_TRACE_FMT_BEGIN("Last_SOF#(%d)", -1);

  // TODO(MTK): add stream on check
  // while (eventLooping_.load(std::memory_order_acquire) &&
  //        (state_ == STREAM_ON ||
  //         state_ == STREAM_ON_WITH_FRAME)) {
  std::vector<SharedV4L2Device> devices;
  devices.push_back(subdevice);
  V4L2DeviceEPoller poller(std::move(devices));
  while (eventLooping_.load(std::memory_order_acquire)) {
    auto pollStatus = poller.Poll(500);
    const auto& pfd((*pollStatus.second)[0]);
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
              if (UNLIKELY(CAM_TRACE_ENABLED())) {
                if (isWaiting) {
                  CAM_TRACE_FMT_END();
                  isWaiting = false;
                }
                CAM_TRACE_FMT_END();  // end of previous Last_SOF
                CAM_TRACE_FMT_BEGIN("SOF:v4l2(%d)hw(%d)", event.sequence,
                                    event.u.frame_sync.frame_sequence);
              }

              DLOGD("engineId(%d) type(%s) V4L2_EVENT_FRAME_SYNC "
                "frame_number(%u) %s event.timestamp(%" PRIu64 ")ns",
                engineId_, engineType.c_str(),
                event.u.frame_sync.frame_sequence,
                pipemgr_->CurrentTime(timeString),
                event.timestamp.tv_sec * kOneSecondInNano +
                event.timestamp.tv_nsec);

              std::lock_guard<std::mutex> _l(eventListenerListLock_);
              if (UNLIKELY(switchNumber_.size())) {
                if (switchNumber_.front() <=
                    event.u.frame_sync.frame_sequence) {
                  if (switchNumber_.front() < event.u.frame_sync.frame_sequence)
                    LOGW("Miss frame_sequence(%u)", switchNumber_.front());
                  // found the specified frame_sequence number
                  if (!eventListenerList_.empty()) {
                    LOGD("receive frame_sequence(%u) after raw-switch, "
                      "engineId(%d) type(%s) remove sensorId(%d)'s listener"
                      "(0x%" PRIxPTR ")", event.u.frame_sync.frame_sequence,
                      engineId_, StringProvider::toString(engineType_).c_str(),
                      eventListenerList_.front()->getId(),
                      reinterpret_cast<intptr_t>(
                        eventListenerList_.front().get()));
                    // update base number
                    sequenceCountbase = switchNumber_.front() - 1;
                    // remove listener and switch number
                    eventListenerList_.pop_front();
                    switchNumber_.pop_front();
                  }
                } else {
                  CAM_TRACE_FMT_BEGIN("waiting for frame_sequence(%u)",
                    switchNumber_.front());
                  isWaiting = true;
                  LOGW("waiting 1st frame_sequence(%u) after raw-switch",
                       switchNumber_.front());
                }
              }
              if (!eventListenerList_.empty()) {
                SofEvent data(
                  event.sequence,
                  event.u.frame_sync.frame_sequence - sequenceCountbase,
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
              [[maybe_unused]] auto ret = ::memcpy(&sensorTriggerEvent,
                                                   event.u.data,
                                                   sizeof(event.u.data));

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
              // instread of frame done completed.
              std::lock_guard<std::mutex> _l(eventListenerListLock_);
              if (!eventListenerList_.empty() &&
                  pipemgr_->isEnableBufferDump(getEngineType()))
                eventListenerList_.front()->onRequestDumped(event.u.frame_sync);
              else
                LOGW("engineId(%d) type(%s) receive V4L2_EVENT_REQUEST_DUMPED "
                     "with frame_sync(%u) but eventListenerList is empty(%d) or"
                     "buffer dump is not enabled(%d)",
                      engineId_, engineType.c_str(),
                      event.u.frame_sync.frame_sequence,
                      eventListenerList_.empty(),
                      !pipemgr_->isEnableBufferDump(getEngineType()));
            }
            break;
            case V4L2_EVENT_ERROR:
            {
              // something wrong at driver
              char msg[sizeof(event.u.data)];
              [[maybe_unused]] auto ret = memcpy(msg, &event.u.data,
                                                 sizeof(event.u.data));
              pipemgr_->hasErrorRaised_.store(true, std::memory_order_release);
              LOGE("V4L2_EVENT_ERROR(%s), KE encountered, please check it.",
                    msg);
              if (UNLIKELY(::sleep(1) != 0))
                LOGE("sleep fail");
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
  enqueCnt_ = 0;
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
  for (const auto& [nodeId, pool] : bufferPool_)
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
