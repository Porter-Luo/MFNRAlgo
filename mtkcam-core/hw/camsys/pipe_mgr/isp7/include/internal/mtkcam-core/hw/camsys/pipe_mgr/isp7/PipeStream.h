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

#ifndef HW_CAMSYS_PIPE_MGR_ISP7_INCLUDE_INTERNAL_MTKCAM_CORE_HW_CAMSYS_PIPE_MGR_ISP7_PIPESTREAM_H_
#define HW_CAMSYS_PIPE_MGR_ISP7_INCLUDE_INTERNAL_MTKCAM_CORE_HW_CAMSYS_PIPE_MGR_ISP7_PIPESTREAM_H_

#include <internal/mtkcam-core/hw/camsys/pipe_mgr/isp7/Types.h>
#include <internal/mtkcam-core/hw/camsys/pipe_mgr/isp7/EventAvailableListener.h>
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
class PipeStream final : public IPipeStream {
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

  EPipeMgr allocateKernelWorkingBuffer(uint64_t size) override;
  EPipeMgr freeKernelWorkingBuffer() override;
  uint64_t getKernelWorkingBufferSize() const override;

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
      META_OUTPUT_2,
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
      DRZS4N_OUTPUT_2,
      DRZS4N_OUTPUT_3,
      RZH1N2T_OUTPUT_1,
      RZH1N2T_OUTPUT_2,
      RZH1N2T_OUTPUT_3,
      SVIMGO_OUTPUT_1,
      SVIMGO_OUTPUT_2,
      UNKNOWN_ENTITY = UINT32_MAX,
  };  // enum class CamsysPipelineEntity
  static EntityId toEntityId(pipemgr::isp7::NodeId nodeId);
  static pipemgr::isp7::NodeId toNodeId(EntityId entityId);
  EntityId toEngineEntityId(const std::string& enginePrefix) const;
  EntityId toStreamEntityId(const std::string& engineName,
                            const std::string& streamSuffix) const;

  // move media entity into PipeStream
  int32_t addMediaEntity(EntityId id, SharedMediaEntity&& entity);
  // add video node's file descriptor to PipeStream
  EPipeMgr addVideoNode(
    pipemgr::isp7::NodeId nodeId,
    std::shared_ptr<V4L2VideoNode>&& videoNode);

  std::shared_ptr<V4L2VideoNode> getVideoNode(
    pipemgr::isp7::NodeId nodeId) const;

  // clear all video nodes
  void clearAllVideoNodes();

  // get all video nodes
  using VideoNodeMap = std::unordered_map<
    pipemgr::isp7::NodeId, std::shared_ptr<V4L2VideoNode>>;
  VideoNodeMap getAllVideoNodes() const;
  void dumpAllVideoNodes() const;

  bool isState(State s) const;
  bool isActive() const;
  bool isSuspend() const;
  bool isIdle() const;
  bool isSwitching() const;
  void switching(bool process);
  bool isFeatureChanging(int32_t requestFd = -1) const;
  void featureChanging(bool process);
  void featureChangeRequest(int32_t requestFd);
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
                uint32_t& sequence);

  int32_t deque(uint32_t sensorId,
                pipemgr::isp7::NodeId nodeId,
                uint32_t& sequence,
                uint64_t& timestamp,
                bool& bad);

  // Register the job to the back of the job queue.
  // If listener is available, invokes onJobAvailable() after registration.
  // If the toPriority is true, the job is registered to the front of the
  // job queue instead.
  EPipeMgr registerJob(const SensorPipeJob& job, bool topPriority = false);
  EPipeMgr deregisterJob(const SensorPipeJob& job);
  EPipeMgr deregisterAndRegisterJob(
    const SensorPipeJob& job,
    std::weak_ptr<JobAvailableListener> listener,
    bool topPriority = false);
  bool hasFrontJob(isp7::SensorId sensorId) const;
  std::pair<SensorPipeJob, bool> frontJob(isp7::SensorId sensorId);
  bool notifyFrontJob() const;
  std::size_t jobAmount() const;
  void dumpJobQueue() const;
  bool isAllLicenseRelease() const;

  uint32_t getPipelineSchema() const;
  void setPipelineSchema(uint32_t pipelineSchema);

  // append listener to the tail of the event listener list
  void appendEventAvailableListener(
    std::unique_ptr<EventAvailableListener>&& listener);
  // remove listener from the head of the event listener list
  void removeEventAvailableListener();

  void startEventLoop();
  void stopEventLoop();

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

  mutable std::mutex stateLock_;
  PipeStream::State state_;

  mutable std::mutex bufferPoolLock_;
  std::unordered_map<pipemgr::isp7::NodeId, std::shared_ptr<V4L2BufferPool>>
      bufferPool_;

  // key: EntityId
  // value: a hash table of entity name key -> Camsys pipeline MediaEntity
  mutable std::mutex camsysPipelineSetLock_;
  std::unordered_map<EntityId, SharedMediaEntity> camsysPipelineSet_;

  mutable std::mutex enqLock_;
  mutable std::mutex deqLock_;

  mutable std::mutex waitDrainLock_;
  std::condition_variable waitDrainCv_;
  bool isDrain_ = false;

  std::atomic_bool isSwitching_ { false };
  std::atomic_bool isFeatureChanging_ { false };

  std::atomic_bool isVideoNodeBufRequested_ { false };

  mutable std::mutex featureLock_;
  int32_t featureChangeRequestFd_ { -1 };

  mutable std::mutex sensorPipeJobQueueLock_;
  // TODO(MTK): can be refactored to std::weak_ptr<> to avoid copy construction
  // and refcount interference.
  std::list<SensorPipeJob> sensorPipeJobQueue_;

  std::atomic_uint32_t pipelineSchema_ { PipelineSchema::NONE };

  std::atomic<bool> eventLooping_ {false};
  std::thread eventThread_;

  mutable std::mutex eventListenerListLock_;
  // TODO(MTK): can be refactored to std::weak_ptr<> to avoid copy construction
  // and refcount interference.
  std::list<std::unique_ptr<EventAvailableListener>> eventListenerList_;

  mutable std::mutex kernelWorkingBufferLock_;
  std::shared_ptr<mcam::IImageBuffer> kernelWorkingBuffer_ { nullptr };

  mutable std::mutex videoNodeMapLock_;
  VideoNodeMap videoNodeMap_;

  // check if the state transition is fom oldState to newState
  // (represented by expectedNewState)
  bool isStateTransitionLocked(State oldState,
                               State newState,
                               State expectedNewState) const;

  EPipeMgr registerJobLocked(
    const SensorPipeJob& job, bool topPriority = false);
  EPipeMgr deregisterJobLocked(const SensorPipeJob& job);
  bool hasFrontJobLocked(isp7::SensorId sensorId) const;

  void eventLoop();

  void dumpAllVideoNodesLocked() const;
};  // class PipeStream

}  // namespace isp7
}  // namespace pipemgr
}  // namespace camsys
}  // namespace NSCam

#endif  // HW_CAMSYS_PIPE_MGR_ISP7_INCLUDE_INTERNAL_MTKCAM_CORE_HW_CAMSYS_PIPE_MGR_ISP7_PIPESTREAM_H_
