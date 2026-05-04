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

#ifndef HW_CAMSYS_PIPE_MGR_ISP7S_INCLUDE_INTERNAL_MTKCAM_CORE_HW_CAMSYS_PIPE_MGR_ISP7S_PIPESTREAM_H_
#define HW_CAMSYS_PIPE_MGR_ISP7S_INCLUDE_INTERNAL_MTKCAM_CORE_HW_CAMSYS_PIPE_MGR_ISP7S_PIPESTREAM_H_

#include <internal/mtkcam-core/hw/camsys/pipe_mgr/isp7s/Types.h>
#include <internal/mtkcam-core/hw/camsys/pipe_mgr/isp7s/EventAvailableListener.h>
#include <internal/mtkcam-core/hw/camsys/pipe_mgr/isp7s/DequeListener.h>
#include <mtkcam-core/hw/camsys/pipe_mgr/isp7/IPipeStream.h>
#include <mtkcam-core/hw/camsys/pipe_mgr/isp7/PipeConfig.h>
#include <mtkcam-interfaces/utils/sys/FileDescriptor.h>
#include <mtkcam-interfaces/hw/camsys/pipe_mgr/PipeMgrDefs.h>
#include <mtkcam-interfaces/hw/camsys/pipe_mgr/ChannelId.h>

#include <mc/MediaEntity.h>

#include <atomic>
#include <cstdint>
#include <list>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <tuple>
#include <unordered_map>
#include <utility>
#include <vector>
#include <shared_mutex>

namespace NSCam {
namespace camsys {
namespace pipemgr {
namespace isp7 {

class PipeMgr;

/**
 * @brief PipeStream is a container of engines (RAW/MRAW/CAMSV) and
 * streams (DMAs).
 *
 */
// TODO(MTK): move PipeStream to standalone source/header files
class PipeStream final {
 public:
  // TODO(MTK): update state transition
  /**
   * @brief PipeStream state
   *
   * Allowed state transitions:
   * digraph PipeStream_FSM {
   *  ENTRY[shape=doublecircle,label="start"];
   *  EXIT[shape=doublecircle,label="end"];
   *
   *  ENTRY->INIT [label="PipeStream construction"]
   *  INIT       -> IDLE           [label="bound to a SensorPipe"]
   *  IDLE       -> ACTIVE         [label="start()"]
   *  SUSPEND    -> ACTIVE         [label="start()"]
   *  ACTIVE     -> IDLE           [label="stop(true)"]
   *  ACTIVE     -> SUSPEND        [label="stop(false)"]
   *  ACTIVE     -> ACTIVE         [label="enque()"]
   *  ACTIVE     -> ACTIVE         [label="deque()"]
   *}
   */
  enum class State : uint32_t {
      INIT,
      IDLE,
      ACTIVE,
      SUSPEND,
  };
  static std::string toString(PipeStream::State state);

  PipeStream(const std::string& enginePrefix,
             uint32_t engineId,
             std::shared_ptr<PipeMgr> pipeMgr,
             std::string* debugMsg = nullptr);
  ~PipeStream();

  enum class EntityId : uint32_t {
      RAW,
      CAMSV,
      MRAW,
      RAW_INPUT_2,
      RAW_OUTPUT,
      CAMSV_OUTPUT,
      META_INPUT,
      META_OUTPUT_0,
      META_OUTPUT_1,
      EXTMETA_OUTPUT_0,
      EXTMETA_OUTPUT_1,
      EXTMETA_OUTPUT_2,
      MRAW_META_INPUT,
      MRAW_META_OUTPUT_0,
      YUV_OUTPUT_1,
      YUV_OUTPUT_2,
      YUV_OUTPUT_3,
      YUV_OUTPUT_4,
      YUV_OUTPUT_5,
      DRZS4N_OUTPUT_1,
      DRZS4N_OUTPUT_3,
      RZH1N2T_OUTPUT_1,
      RZH1N2T_OUTPUT_2,
      RZH1N2T_OUTPUT_3,
      SVIMGO_OUTPUT_1,
      SVIMGO_OUTPUT_2,
      IPU_OUTPUT,
      DRZB2N_OUTPUT_1,
      CAMSV_EXT_OUTPUT,
      UNKNOWN_ENTITY = UINT32_MAX,
  };  // enum class CamsysPipelineEntity
  static EntityId toEntityId(pipemgr::isp7::NodeId nodeId);
  static pipemgr::isp7::NodeId toNodeId(EntityId entityId);
  EntityId toEngineEntityId(const std::string& enginePrefix) const;
  EntityId toStreamEntityId(const std::string& engineName,
                            const std::string& streamSuffix) const;

  // move media entity into PipeStream
  int32_t addMediaEntity(EntityId id, SharedMediaEntity&& entity);

  bool isState(State s) const;
  bool isActive() const;
  bool isSuspend() const;
  bool isIdle() const;
  bool isSwitching() const;
  void switching(bool process);
  bool isBufSetup() const;
  void updateBufSetupStatus(bool hasBuf);
  int32_t transitState(PipeStream::State state);
  EngineType getEngineType() const;
  static EngineType toEngineType(pipemgr::isp7::NodeId nodeId);
  uint32_t getEngineId() const;
  SharedMediaEntity getEngine() const;
  std::shared_ptr<V4L2BufferPool> getBufferPool(pipemgr::isp7::NodeId nodeId);
  SharedMediaEntity getStream(pipemgr::isp7::NodeId nodeId) const;
  std::unordered_map<EntityId, SharedMediaEntity> getPipelineSet() const;
  // return true if engineName is the same as the
  // PipeStream's engine name
  bool belongs(const std::string& engineName) const;
  // return true if the PipeStream instance contains Stream of nodeId
  bool contains(pipemgr::isp7::NodeId nodeId);

  int32_t wait();
  int32_t notify();
  void clearNotification();

  int32_t enque(int32_t requestFd,
                uint32_t sensorId,
                pipemgr::isp7::NodeId nodeId,
                uint32_t bufFd,
                uint32_t& bufIdx,
                SyncCache syncCache = SyncCache::SYNC_CACHE_DEFAULT);

  int32_t deque(uint32_t sensorId,
                pipemgr::isp7::NodeId nodeId,
                uint32_t& sequence,
                uint64_t& timestamp,
                bool& bad);
  int32_t dequeWithoutPoll(uint32_t sensorId,
                pipemgr::isp7::NodeId nodeId,
                uint32_t& sequence,
                uint64_t& timestamp,
                bool& bad);

  // Register the job to the back of the job queue.
  // If listener is available, invokes onJobAvailable() after registration.
  // If the toPriority is true, the job is registered to the front of the
  // job queue instead.
  EPipeMgr registerJob(const SensorPipeJob& job, bool topPriority = false);
  EPipeMgr registerRawPipeJob(const RawPipeJob& job, bool topPriority = false);
  EPipeMgr deregisterJob(const SensorPipeJob& job);
  EPipeMgr deregisterRawPipeJob(const RawPipeJob& job);
  EPipeMgr deregisterAndRegisterJob(
    const SensorPipeJob& job, bool topPriority = false);
  EPipeMgr deregisterAndRegisterRawPipeJob(
    const RawPipeJob& job, bool topPriority = false);
  bool hasFrontJob(isp7::SensorId sensorId) const;
  bool hasFrontRawPipeJob(const uint32_t rawPipeId) const;
  std::pair<SensorPipeJob, bool> frontJob(isp7::SensorId sensorId);
  std::pair<RawPipeJob, bool> frontRawPipeJob(const uint32_t rawPipeId);
  int32_t updateInflightJob(SensorPipeJob& job);
  int32_t updateInflightJob(RawPipeJob& job);
  std::pair<int32_t, bool> updateInflightJob(
    isp7::SensorId sensorId, const DataInfo& dataInfo, SensorPipeJob& job,
    bool needFillTimestamp = true);
  std::pair<int32_t, bool> updateInflightJob(
    uint32_t rawPipeId, const DataInfo& dataInfo, RawPipeJob& job,
    bool needFillTimestamp = true);
  void getInflightJob(isp7::SensorId sensorId,
                      const std::vector<AvailableNode>& availableNodes,
                      SensorPipeJob& job);
  void getInflightRawPipeJob(const uint32_t rawPipeId,
                      const std::vector<AvailableNode>& availableNodes,
                      RawPipeJob& job);
  bool notifyFrontJob() const;
  void waitForJob(isp7::SensorId sensorId);
  void notifyForJob(isp7::SensorId sensorId);
  void waitForRawPipeJob(const uint32_t rawPipeId);
  std::size_t jobAmount() const;
  std::size_t rawPipeJobAmount() const;
  void dumpJobQueue() const;
  void dumpRawPipeJobQueue() const;
  bool isAllLicenseRelease() const;

  // attach/de-attach kernel working buffer to kernel
  EPipeMgr attachKernelWorkingBuffer(const int32_t fd,
                                     const uint64_t size);
  EPipeMgr detachKernelWorkingBuffer(int32_t& fd);

  uint32_t getPipelineSchema() const;
  void setPipelineSchema(uint32_t pipelineSchema);
  int32_t getHDRtimestampinfo(
    struct mtk_cam_hdr_timestamp_info &hdrTimeStamp);

  // append listener to the tail of the event listener list
  void appendEventAvailableListener(
    std::unique_ptr<EventAvailableListener>&& listener);
  // remove listener from the head of the event listener list
  void removeEventAvailableListener();
  uint32_t getAvailableEnqueId() {
    return availableEnqueId_.load(std::memory_order_acquire);
  }
  void setAvailableEnqueId(uint32_t id) {
    return availableEnqueId_.store(id, std::memory_order_release);
  }
  int32_t setValidFd(int32_t requestFd) {
    return validFd_.exchange(requestFd, std::memory_order_acq_rel);
  }
  int32_t getValidFd() const {
    return validFd_.load(std::memory_order_acquire);
  }

  /**
   * return inflight video nodes and video devices thereof
   *
   * @param[in] nodeIdList: a node ID list of interest
   * @param[in] needOutput: search video capture devices by default;
   * search video output devices as well if needOutput is true
   */
  std::pair<std::vector<pipemgr::isp7::NodeId>, std::vector<SharedV4L2Device>>
  getInflightVideoNodesByNodeId(
    const std::vector<pipemgr::isp7::NodeId>& nodeIdList,
    bool needOutput = false) const;


  /**
   * return inflight video nodes by sensor ID / rawPipe ID
   *
   * @param[in] sensorId: a sensor ID used to search the inflight job queue
   * @param[in] nodeIdList: a node ID list of interest
   * @return a node ID list of inflight video nodes belonging to the sensor ID
   */
  std::vector<pipemgr::isp7::NodeId> getInflightVideoNodesBySensorId(
    isp7::SensorId sensorId,
    const std::vector<std::pair<NodeId, ChannelId>>& nodeIdList) const;
  std::unordered_map<pipemgr::isp7::NodeId, std::pair<int64_t, int32_t>>
    getInflightNodeIdsBySensorId(isp7::SensorId sensorId) const;

  void getInflightInfosBySensorId(
      isp7::SensorId sensorId, JobInfoArray& inflightMap) const;

  void getInflightInfosByRawPipeId(
      const uint32_t rawPipeId, JobInfoArray& inflightMap) const;

  void getInflightVideoNodesByJobInfo(
      const JobInfoArray& inflightMap, const ChannelId chId,
      std::vector<pipemgr::isp7::NodeId>& nodeIds,
      std::vector<SharedV4L2Device>& devices,
      std::vector<ChannelId>& chIds) const;

  std::vector<pipemgr::isp7::NodeId> getInflightVideoNodesByRawPipeId(
    const uint32_t rawPipeId,
    const std::vector<std::pair<NodeId, ChannelId>>& nodeIdList) const;
  std::unordered_map<pipemgr::isp7::NodeId, std::pair<int64_t, int32_t>>
    getInflightNodeIdsByRawPipeId(const uint32_t rawPipeId) const;

  void startEventLoop();
  void stopEventLoop();

  EPipeMgr resetViewfinder(int32_t value = 0);
  void cleanBufferPoolCache(uint64_t nodeIds);

  void dump() const;

 private:
  std::shared_ptr<PipeMgr> pipemgr_;
  // NOTE: engine prefix   + engine ID = engine name
  // e.g. "mtk-cam raw-"   +    0      = "mtk-cam raw-0"
  //      "mtk-cam camsv-" +    0      = "mtk-cam camsv-0"
  const std::string enginePrefix_;
  const uint32_t engineId_;
  const std::string engineName_;
  const std::string pipeStreamPrefix_;
  const EntityId engineEntityId_;
  EngineType engineType_;

  const std::unordered_map<NodeId, bool> syncCacheMap_ {
    {NODE_ID_SV_MAIN_STREAM, true},
    {NODE_ID_MRAW_META_STATS_CFG, false},
  };

  mutable std::mutex stateLock_;
  PipeStream::State state_;

  mutable std::shared_mutex bufferPoolLock_;
  std::unordered_map<pipemgr::isp7::NodeId, std::shared_ptr<V4L2BufferPool>>
      bufferPool_;

  // key: EntityId
  // value: a hash table of entity name key -> Camsys pipeline MediaEntity
  std::unordered_map<EntityId, SharedMediaEntity> camsysPipelineSet_;

  mutable std::mutex enqLock_;
  mutable std::mutex deqLock_;

  mutable std::mutex waitDrainLock_;
  std::condition_variable waitDrainCv_;
  bool isDrain_ = false;

  std::atomic_bool isSwitching_ { false };

  std::atomic_bool isVideoNodeBufRequested_ { false };

  mutable std::mutex sensorPipeJobQueueLock_;
  std::condition_variable sensorPipeJobQueueCv_;
  // TODO(MTK): can be refactored to std::weak_ptr<> to avoid copy construction
  // and refcount interference.
  std::list<SensorPipeJob> sensorPipeJobQueue_;
  isp7::SensorId exitWaitForJobId_ {NO_SENSOR};

  mutable std::mutex rawPipeJobQueueLock_;
  std::condition_variable rawPipeJobQueueCv_;
  std::list<RawPipeJob> rawPipeJobQueue_ = {};

  std::atomic_uint32_t pipelineSchema_ { PipelineSchema::NONE };

  std::atomic_int32_t validFd_ { -1 };

  std::atomic<bool> eventLooping_ {false};
  std::thread eventThread_;

  // fd of current attached kernel working buffer
  std::atomic<std::int32_t> bufferFd_ {-1};

  mutable std::mutex eventListenerListLock_;
  // TODO(MTK): can be refactored to std::weak_ptr<> to avoid copy construction
  // and refcount interference.
  std::list<std::unique_ptr<EventAvailableListener>> eventListenerList_;
  // To identify if enqued-sensorId is legal
  std::atomic_uint32_t availableEnqueId_ {NO_SENSOR};

  mutable std::mutex kernelWorkingBufferLock_;
  std::shared_ptr<mcam::IImageBuffer> kernelWorkingBuffer_ { nullptr };

  // check if the state transition is fom oldState to newState
  // (represented by expectedNewState)
  bool isStateTransitionLocked(State oldState,
                               State newState,
                               State expectedNewState) const;

  EPipeMgr registerJobLocked(
    const SensorPipeJob& job,
    bool topPriority = false, bool notifyJobListener = true);
  EPipeMgr registerRawPipeJobLocked(
    const RawPipeJob& job, bool topPriority = false,
    bool notifyJobListener = true);
  EPipeMgr deregisterJobLocked(const SensorPipeJob& job);
  EPipeMgr deregisterRawPipeJobLocked(const RawPipeJob& job);
  bool hasFrontJobLocked(isp7::SensorId sensorId) const;
  bool hasFrontRawPipeJobLocked(const uint32_t rawPipeId) const;
  void eventLoop();
};  // class PipeStream

}  // namespace isp7
}  // namespace pipemgr
}  // namespace camsys
}  // namespace NSCam

#endif  // HW_CAMSYS_PIPE_MGR_ISP7S_INCLUDE_INTERNAL_MTKCAM_CORE_HW_CAMSYS_PIPE_MGR_ISP7S_PIPESTREAM_H_
