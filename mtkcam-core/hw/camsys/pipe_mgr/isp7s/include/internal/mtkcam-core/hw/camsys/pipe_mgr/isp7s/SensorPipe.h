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

#ifndef HW_CAMSYS_PIPE_MGR_ISP7S_INCLUDE_INTERNAL_MTKCAM_CORE_HW_CAMSYS_PIPE_MGR_ISP7S_SENSORPIPE_H_
#define HW_CAMSYS_PIPE_MGR_ISP7S_INCLUDE_INTERNAL_MTKCAM_CORE_HW_CAMSYS_PIPE_MGR_ISP7S_SENSORPIPE_H_

#include <unistd.h>

#include <imgsensor-user_vnd.h>

#include <internal/mtkcam-core/hw/camsys/pipe_mgr/isp7s/DequeHelper.h>
#include <internal/mtkcam-core/hw/camsys/pipe_mgr/isp7s/DequeListener.h>
#include <internal/mtkcam-core/hw/camsys/pipe_mgr/isp7s/EventAvailableListener.h>
#include <internal/mtkcam-core/hw/camsys/pipe_mgr/isp7s/Types.h>
#include <internal/mtkcam-core/hw/camsys/pipe_mgr/isp7s/Utility.h>

#include <mtkcam-core/hw/camsys/pipe_mgr/isp7/Error.h>
#include <mtkcam-core/hw/camsys/pipe_mgr/isp7/ISensorPipe.h>
#include <mtkcam-core/hw/external/IEventHandler.h>
#include <video/mtk_camera-v4l2-controls.h>

#include <condition_variable>
#include <cstdint>
#include <deque>
#include <list>
#include <fstream>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <tuple>
#include <utility>
#include <vector>
#include <atomic>
#include <shared_mutex>

namespace NSCam {
namespace external {
struct ExternalIspEventListener;
}  // namespace external

namespace camsys {
namespace pipemgr {
namespace isp7 {

class PipeMgr;
class PipeStream;
class RequestLicenseMgr;

class SensorPipe : public ISensorPipe,
                   public JobAvailableListener,
                   public std::enable_shared_from_this<SensorPipe> {
 public:
  using SensorToSensorInterfacePair =
      std::pair<SharedMediaEntity, SharedMediaEntity>;
  SensorPipe(isp7::SensorId sensorId, int32_t openId,
             SensorToSensorInterfacePair sensorToSeninf,
             std::shared_ptr<PipeMgr> pipeMgr);
  SensorPipe(SensorPipe&& sensorPipe);
  SensorPipe(const SensorPipe&) = delete;
  SensorPipe& operator=(const SensorPipe&) = delete;
  ~SensorPipe();

  /**
   * ISensorPipe
   */
  uint32_t getId() override;
  int32_t startSensor(SENSOR_STREAM_MODE mode =
                      SENSOR_STREAM_MODE_NORMAL) override;
  int32_t start() override;  // TO BE REMOVED
  int32_t start(std::shared_ptr<IEventListener> listener,
                std::shared_ptr<SensorPipeJobListener_T> jobListener) override;
  int32_t stopSensor(SENSOR_STREAM_MODE mode =
                     SENSOR_STREAM_MODE_NORMAL) override;
  int32_t stop(StopOption opt = RELEASE_ALL) override;
  int32_t setSensorControl(mtk_sensor_driver_control setting,
                           int32_t requestFd) override;
  int32_t drain() override;
  int32_t waitUntilDrain() override;
  EPipeMgr signalLastEnqueDone() override;
  EPipeMgr signalLastDequeDone() override;
  int32_t enque(SensorPipeJob& job,
                std::unique_ptr<IRequestLicense>&& requestLicense) override;
  int32_t deque(SensorPipeJob& job) override;
  // TO BE REMOVED +++
  bool waitSof(int64_t& message, SofEvent& event) override;
  bool waitRequestDue(int64_t& message) override;
  void signalSof(int64_t const& message) override;
  void signalRequestDue(int64_t const& message) override;
  // TO BE REMOVED ---
  int32_t queryCoreInputSize(uint32_t& width, uint32_t& height) override;
  int32_t queryPixelMode(uint32_t& pixelMode) override;
  uint32_t queryExtMetaSize(uint32_t scenario) const;
  int32_t queryPDESize(uint32_t& pdi, uint32_t& pdo) const;
  void cleanBufferCache(uint64_t nodeIds) override;

  /**
   * IRequestLicenseOperator
   */
  std::unique_ptr<IRequestLicense> acquire() override;
  std::unique_ptr<IRequestLicense> duplicate(int32_t availableFd) override;
  void release(std::unique_ptr<IRequestLicense>&& reqLicense,
               bool synchronous, bool verbose) override;

  /**
   * JobAvailableListener
   */
  void onJobAvailable() override;

  // set the PipeStream instance which is bound to the SensorPipe instance
  void setBoundPipeStream(ChannelId channelId,
                          std::shared_ptr<PipeStream> boundPipeStream);
  void setBoundPipeStreamLocked(ChannelId channelId,
                          std::shared_ptr<PipeStream> boundPipeStream);
  std::shared_ptr<PipeStream> getBoundPipeStream(ChannelId channelId);
  std::shared_ptr<PipeStream> getBoundPipeStreamLocked(ChannelId channelId);

  SharedMediaEntity getSensor() const;
  SharedMediaEntity getSensorInterface() const;

  // get the sensor's static information by sensorScenario
  struct mtk_sensor_static_param getSensorStaticInformation(
      uint32_t sensorScenario,
      int32_t& status) const;

  // get the sensor's supported seamless switch sensor scenario IDs of
  // a sensorScenario.
  std::vector<uint32_t> getSeamlessSensorScenarios(uint32_t sensorScenario,
                                                   int32_t& status) const;

  struct mtk_stagger_info getStaggerInfo(uint32_t sensorScenario,
                                         int32_t& status) const;

  bool isSensorVcFeature(uint32_t sensorScenario, VC_FEATURE vcFeature) const;
  void onFirstFrameQueued();

  void setScenario(const struct mtk_cam_scen& scen);
  std::tuple<uint32_t, uint32_t> queryFrameLengthInfo() const;

  int32_t setValidFd(int32_t requestFd) {
    return validFd_.exchange(requestFd, std::memory_order_acq_rel);
  }

  void queryTimestamp(uint64_t& boottime, uint64_t& monotime,
                      uint64_t*& pTimestamp, DataInfo& data,
                      const uint64_t timestamp);

  void resetAvailableEnqueId(std::shared_ptr<PipeStream>& pipeStream) {
    // make sure enque has processed done and reset
    std::lock_guard l(enqueueOpLock_);
    pipeStream->setAvailableEnqueId(NO_SENSOR);
  }

  struct EventHandlerImpl : NSCam::external::IEventHandler {
    explicit EventHandlerImpl(SensorPipe& parent);
    void handleEsdRecovery() override;

    SensorPipe& parent_;
  };

 protected:
  std::atomic_int32_t openId_ { -1 };
  std::atomic_int32_t validFd_ { -1 };

  mutable std::mutex sensorToSeninfLock_;
  SensorToSensorInterfacePair sensorToSeninf_;

  std::shared_ptr<PipeMgr> pipemgr_;

  /**
   * @brief SensorPipe internal state
   *
   * Allowed state transitions:
   * digraph SensorPipe_FSM {
   *  ENTRY[shape=doublecircle,label="start"];
   *  EXIT[shape=doublecircle,label="end"];
   *
   *  ENTRY->INIT [label="SensorPipe construction"]
   *  INIT                          -> STREAM_ON              [label="start()"]
   *  INIT                          -> STREAM_OFF_WITH_FRAME  [label="enque()"]
   *  STREAM_ON                     -> STREAM_OFF_IN_PROGRESS [label="stop()"]
   *  STREAM_ON                     -> STREAM_ON_WITH_FRAME   [label="enque()"]
   *  STREAM_OFF_WITH_FRAME         -> STREAM_ON_WITH_FRAME   [label="start()"]
   *  STREAM_OFF                    -> STREAM_ON              [label="start()"]
   *  STREAM_ON_WITH_FRAME          -> STREAM_OFF_IN_PROGRESS [label="stop()"]
   *  STREAM_OFF_IN_PROGRESS        -> STREAM_OFF             [label="stop()"]
   *  STREAM_OFF                    -> STREAM_OFF_WITH_FRAME  [label="enque()"]
   *}
   */
  enum class State : uint32_t {
    INIT,
    STREAM_OFF,
    STREAM_OFF_WITH_FRAME,
    STREAM_OFF_IN_PROGRESS,
    STREAM_ON,
    STREAM_ON_WITH_FRAME,
  };

  static std::string toString(SensorPipe::State state);

  mutable std::mutex stateLock_;
  SensorPipe::State state_;

  mutable std::mutex extIspListenerLock_;
  std::unique_ptr<::NSCam::external::ExternalIspEventListener> extIspListener_;

  void setExternalIspEventListener(
    std::unique_ptr<::NSCam::external::ExternalIspEventListener>&& listener);

 private:
  class DataDumpJob {
   public:
    DataDumpJob() = default;
    virtual ~DataDumpJob() = default;

    int64_t frameIdx_ = 0;
    int64_t jobIdx_ = 0;
    std::string dumpFileName_;
  };  // class DataDumpJob

  class PipeJobQue {
   public:
    PipeJobQue() = default;
    ~PipeJobQue() = default;

    bool get(int64_t reqJobId, SensorPipeJob& reqJob, bool first = false);
    void add(SensorPipeJob const& reqJob);
    void addFront(SensorPipeJob const& reqJob);
    void del(int64_t reqJobId);
    int32_t size();

   private:
    mutable std::mutex queLock_;
    std::deque<SensorPipeJob> que_;
  };  // class PipeJobQue

  friend class PipeMgr;

  const isp7::SensorId sensorId_;
  const std::string sensorPipePrefix_;

  // TODO(MTK) check if need a lock
  bool eventWaiting_ = false;

  int64_t eventSofCookie_ = 0;
  int64_t eventDueCookie_ = 0;

  std::mutex lock_;
  std::mutex sensorControlLock_;
  char streamonTimeString_[TIMEVAL_USEC_L];
  bool isFirstLaunchAndSwitching_ = false;
  std::atomic_bool isLastEnqueRaised_ {false};
  std::atomic<uint64_t> resetBufferIdxCache_ {0};

  // a pair of <current sensorMode, to-be sensorMode>
  std::pair<std::atomic_int32_t, std::atomic_int32_t> sensorModeInfo_ {-1, -1};
  mutable std::mutex seamlessGroupLock_;
  std::vector<uint32_t> seamlessGroup_;

  mutable std::shared_mutex pipeStreamLock_;
  std::shared_ptr<PipeStream> pipeStream_;

  mutable std::shared_mutex slavePipeStreamsLock_;
  std::map<ChannelId, std::shared_ptr<PipeStream>> slavePipeStreams_;

  std::shared_ptr<DequeHelper> dequeHelper_;

  // dump
  bool dataDumping_ = false;
  std::deque<DataDumpJob> dataDumpJobQue_;
  std::mutex dataDumpLock_;
  std::condition_variable dataDumpCv_;
  std::map<int64_t, std::vector<unsigned char>> dataDumpMap_;
  std::mutex dataDumpMapLock_;
  std::condition_variable dataDumpMapCv_;
  PipeJobQue dumpJobQue_;
  std::thread dataDumpThread_;

  // sof
  std::mutex sofEventCondLock_;
  std::condition_variable sofEventCond_;

  std::mutex sofEventListLock_;
  std::list<SofEvent> sofEventList_;

  // request drained
  std::mutex requestDrainedEventCondLock_;
  std::condition_variable requestDrainedEventCond_;

  std::mutex requestDrainedEventListLock_;
  std::deque<uint64_t> requestDrainedEventList_;

  // EventListener registered by Users on calling SensorPipe::Start()
  std::mutex userListenerLock_;
  std::shared_ptr<IEventListener> userListener_;

  std::mutex jobListenerLock_;
  std::shared_ptr<SensorPipeJobListener_T> jobListener_;

  // NOTE: to avoid enque/deque operations from
  // different threads simultaneously, use lock to avoid data race.
  std::mutex enqueueOpLock_;
  std::mutex dequeueOpLock_;

  std::mutex dequeueLock_;
  std::condition_variable dequeueCv_;

  mutable std::mutex drainLock_;
  std::condition_variable drainCv_;

  std::mutex haveEnqueuedLock_;
  std::condition_variable haveEnqueuedCv_;

  // NOTE: need to recycle the oldest used request file descriptor
  // if the size of usedRequestFds_ is
  // greater than kMinimumUsedRequestRequestFds
  static constexpr std::size_t kMinimumUsedRequestRequestFds = 3;
  mutable std::mutex usedRequestFdsLock_;
  std::list<int32_t> usedRequestFds_;

  std::atomic_bool isHandlingEsdRecovery_ {false};
  std::mutex esdRecoveryLock_;
  std::condition_variable esdRecoveryCv_;
  std::shared_ptr<NSCam::external::IEventHandler> eventHandler_ = nullptr;

  bool batchTimeEn_ = true;
  uint64_t lastFrameBoottime_ = 0;
  uint64_t lastFrameMonotime_ = 0;

  mutable std::mutex scenLock_;
  struct mtk_cam_scen scenario_;

  std::atomic_bool isPrevFrmMaster_ {false};

  // epoll fd for deque
  V4L2DeviceEPoller epoller_{
    V4L2DeviceEPoller(std::vector<SharedV4L2Device>({}))};

  class EventAvailableListenerImpl final : public EventAvailableListener {
   public:
      explicit EventAvailableListenerImpl(SensorPipe& parent);
      ~EventAvailableListenerImpl() = default;

      void onFrameSync(const SofEvent& event) override;
      void onRequestDrained(uint64_t timestamp) override;
      void onEndOfStream() override;
      void onEsdRecovery() override;
      void onSensorTriggered(
        const mtk_cam_event_sensor_trigger& event) override;
      void onExtIspCamsysReady() override;
      void onRequestDumped(const v4l2_event_frame_sync& frameSync) override;
      uint32_t getId() override {
        return parent_.getId();
      }

   private:
      SensorPipe& parent_;
  };  // class EventAvailableListenerImpl

  class DequeListenerImpl final : public DequeListener {
   public:
    explicit DequeListenerImpl(SensorPipe& parent) : parent_(parent) {}
    ~DequeListenerImpl() = default;

    void deque(std::vector<AvailableNode>&) override;
    void dropAll(void) override;
    uint32_t getId() override { return parent_.getId(); }
   private:
    SensorPipe& parent_;
  };

  void enqueDataDump(std::string& dumpFile, int64_t jobId, uint32_t sequence);
  int32_t dequeDataDump(SensorPipeJob& job);
  void startDataDumpLocked();
  void stopDataDump();
  void dataDumpHandler();
  int32_t dumpStream(std::string& src, DataDumpJob& job);

  void tryRecycleUsedRequestFd();
  void tryRecycle(int32_t requestFd, bool skipReinitRequest = false);
  int32_t setTgFlash(struct isp7::mtk_flash_driver_control* param,
                     int32_t request_fd);

  // ESD Recovery
  void resetSensor(bool streamOnImmediate = false);
  void resetSensorStreamControl(bool streamOn = true);
  void handleEsdRecovery();
  void onEsdOccur();

  // License checking mechanism. Check whether all licenses in SensorPipeJobQue
  // are released on calling this function.
  void checkLicenseInQue();

  // Sanitize scene's parameters; handle vHDR scenes currently.
  void checkValidSceneParamCombination(const SensorPipeJob& job) const;

  // check information carried through configure() on calling enque()
  void checkConfigurationInfo(PipeStream& pipeStream, const int32_t requestFd,
                              const SensorPipeJob& job);

  // hasJob, EPipeMgr, used by ISensorPipe::deque() only
  std::pair<bool, EPipeMgr> waitForJob(
    PipeStream& pipeStream, SensorPipeJob& job);

  // column name
  // 1. node ID
  // 2. channel ID
  // 3. use self-contained timestamp
  // 4. can be dequeued after non-priority video nodes
  using PriorityNode = std::vector<std::tuple<NodeId, ChannelId, bool, bool>>;
  static const PriorityNode sPriorityNodeIdList;
  // used by SensorPipe::deque() only
  std::pair<int32_t, bool> priorityDeque(
    std::shared_ptr<PipeStream> pipeStream, SensorPipeJob& job);
};  // class SensorPipe

}  // namespace isp7
}  // namespace pipemgr
}  // namespace camsys
}  // namespace NSCam

#endif  // HW_CAMSYS_PIPE_MGR_ISP7S_INCLUDE_INTERNAL_MTKCAM_CORE_HW_CAMSYS_PIPE_MGR_ISP7S_SENSORPIPE_H_
