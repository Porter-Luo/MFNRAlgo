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

#ifndef HW_CAMSYS_PIPE_MGR_ISP7S_INCLUDE_INTERNAL_MTKCAM_CORE_HW_CAMSYS_PIPE_MGR_ISP7S_PIPEMGR_H_
#define HW_CAMSYS_PIPE_MGR_ISP7S_INCLUDE_INTERNAL_MTKCAM_CORE_HW_CAMSYS_PIPE_MGR_ISP7S_PIPEMGR_H_

#include <unistd.h>

#include <internal/mtkcam-core/hw/camsys/pipe_mgr/isp7s/PipeMgrDefs.h>
#include <internal/mtkcam-core/hw/camsys/pipe_mgr/isp7s/SensorPipe.h>
#include <internal/mtkcam-core/hw/camsys/pipe_mgr/isp7s/SensorExternalIspPipe.h>
#include <internal/mtkcam-core/hw/camsys/pipe_mgr/isp7s/RawPipe.h>
#include <internal/mtkcam-core/hw/camsys/pipe_mgr/isp7s/Types.h>
#include <internal/mtkcam-core/hw/camsys/pipe_mgr/isp7s/Utility.h>
#include <mtkcam-interfaces/utils/debug/Properties.h>

#include <imgsensor-user_vnd.h>
#include <kd_imgsensor_define_v4l2_vnd.h>
#include <mtkcam-core/aaahal/ae_mgr/ae_setting.h>
#include <mtkcam-core/hw/camsys/pipe_mgr/isp7/IPipeMgr.h>
#include <mc/MtkCameraV4L2API.h>
#include <mc/MtkMediaCtrlDef.h>

#include <deque>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <sstream>
#include <thread>
#include <tuple>
#include <unordered_map>
#include <utility>
#include <vector>
#include <atomic>
#include <cstdint>

#define TIMESTRING_L 256
#define CTIMER_STRING_L 26
#define FRAME_SYNC_TIME_DIFF_MS (1)

namespace NSCam {
namespace camsys {
namespace pipemgr {
namespace isp7 {

class IPipelineDeployment;
class RequestLicenseMgr;
class PipeStream;

class PipeMgr final : public std::enable_shared_from_this<PipeMgr>,
                      public virtual IPipeMgr,
                      public virtual ISensorPipeProvider,
                      public virtual IRawPipeProvider,
                      public virtual ICamsysDeploymentBuilder,
                      public virtual IPipeCapability {
 public:
  PipeMgr();
  ~PipeMgr();

  /**
   * IRequestLicenseOperator
   */
  std::unique_ptr<IRequestLicense> acquire() override;
  std::unique_ptr<IRequestLicense> duplicate(int32_t availableFd) override;
  void release(std::unique_ptr<IRequestLicense>&& reqLicense,
               bool synchronous, bool verbose) override;

  /**
   * IPipeMgr
   */
  void cleanInstance() override;
  void reset() override;
  uint32_t getSupportStreamAmount() override;
  std::shared_ptr<ICamsysDeployment> getCurrentDeployment() override;
  PipelineDeployStatus tryBuild(
      std::shared_ptr<ICamsysDeployment> const& deployment,
      std::shared_ptr<ICamsysDeployment>& resultDeployment) override;
  PipelineDeployStatus configure(
      std::shared_ptr<ICamsysDeployment> const& deployment,
      std::unique_ptr<IRequestLicense> const& reqLicense) override;
  std::shared_ptr<ICamsysDeploymentBuilder> getDeploymentBuilder() override;
  std::shared_ptr<ISensorPipeProvider> getSensorPipeProvider() override;
  std::shared_ptr<IRawPipeProvider> getRawPipeProvider() override;
  std::shared_ptr<IPipeCapability> getCapabilityConsultant() override;
  std::vector<std::shared_ptr<IPipeStream>> getRAWPipeStreams() override;
  std::tuple<uint32_t, uint32_t> getCurrentSensorFrameLengthInfo(
      uint32_t sensorId,
      uint32_t pipelineSchema = SENSOR_RAW_PIPELINE) override;
  EPipeMgr allocateKernelWorkingBuffer(const uint64_t size,
                                       int32_t& fd) override;
  EPipeMgr allocateKernelWorkingBufferBySensor(const uint32_t sensorId,
                                               const uint64_t size) override;
  EPipeMgr freeKernelWorkingBuffer(const int32_t fd) override;
  EPipeMgr freeKernelWorkingBufferBySensor(const uint32_t sensorId) override;
  void dumpKernelWorkingBuffers() override;
  EPipeMgr allocateSLB() override { return EPipeMgr::NO_ERROR; }
  EPipeMgr freeSLB() override { return EPipeMgr::NO_ERROR; }

  /**
   * ISensorPipeProvider
   */
  std::shared_ptr<ISensorPipe> createSensorPipe(
      uint32_t sensorId, uint32_t pipelineSchema, int32_t openId) override;
  void destroySensorPipe(uint32_t sensorId, uint32_t pipelineSchema) override;

  /**
   * IRawPipeProvider
   */
  std::shared_ptr<IRawPipe> createRawPipe(
      uint32_t const& rawPipeId) override;
  void destroyRawPipe(uint32_t const& rawPipeId) override;

  /**
   * ICamsysDeploymentBuilder
   */
  std::shared_ptr<ICamsysDeployment> createCamsysDeployment() override;

  /**
   * IPipeCapability
   */
  std::vector<uint32_t> queryFormat(NodeId nodeId) override;
  uint32_t queryMaxWidth(NodeId nodeId, uint32_t imageFormat) override;
  uint8_t queryMaxRawNum() override;
  std::shared_ptr<MetaFormat> queryMetaFormat(
    NodeId nodeId, uint32_t imageFormat =
      EImageFormat::eImgFmt_IMPLEMENTATION_DEFINED) override;
  void queryRrzRatioLimit(uint32_t& max, uint32_t& min) override;
  void queryFrzRatioLimit(uint32_t& max, uint32_t& min) override;
  bool isBayerFormat(uint32_t imageFormat) override;
  std::vector<uint32_t> querySensorFormat(
    uint32_t sensorId,
    uint32_t pipelineSchema) override;
  uint32_t queryBufferDepth() override;
  void queryPDESize(PDESize& pdeSize) override;
  uint32_t querySensorExtMetaSize(
    uint32_t sensorId,
    uint32_t sensorScenario,
    uint32_t pipelineSchema) override;

  void init();
  bool haveEnqueued();

  std::shared_ptr<PipeStream> bind(isp7::SensorId sensorId,
    uint32_t pipelineSchema, ChannelId channelId,
    EngineType engineType, const uint64_t kfBufferSize);
  bool unbind(isp7::SensorId sensorId,
    ChannelId channelId,
    EngineType engineType, int32_t requestFd = -1);
  bool unbind(uint32_t m2mId);
  std::shared_ptr<PipeStream> bind(int32_t m2mId, EngineType engineType,
                                   const uint64_t kfBufferSize);
  std::shared_ptr<PipeStream> find(isp7::SensorId sensorId,
    ChannelId channelId);
  std::shared_ptr<PipeStream> find(EngineType engineType);
  std::shared_ptr<PipeStream> find(uint32_t m2mId);
  bool isEnableBufferDump(const EngineType engineType);

  void dump() const;

 private:
  friend class DequeHelper;
  friend class SensorPipe;
  friend class SensorExternalIspPipe;
  friend class RawPipe;
  friend class PipeStream;
  friend class PipeCapability;
  friend class RequestLicenseMgr;

  // record the media entities of dynamic topology
  DeviceTopology deviceTopology_;

  std::shared_ptr<RequestLicenseMgr> requestLicenseMgr_;

  const PipeMgrDefs kDefs_;
  std::shared_ptr<PipeMgr> pipemgr_;
  std::shared_ptr<ICamsysDeployment> camsysDeploy_;
  std::mutex lock_;
  std::mutex pipeLock_;

  mutable std::mutex kernelWorkingBufferLock_;
  // <shared_ptr of IImageBuffer, isBinding>
  using kwBuffer = std::pair<std::shared_ptr<mcam::IImageBuffer>, bool>;
  std::vector<kwBuffer> kernelWorkingBuffers_ = {};

  // TODO(MTK): need a fine-grained lock per hash table
  // key: SensorId, value: sharable SensorPipe instance
  // NOTE: SensorPipe instance(s) ALWAYS exist for sensor-specific operations,
  // schema: SENSOR_RAW_PIPELINE, SENSOR_YUV_PIPELINE
  std::unordered_map<isp7::SensorId, std::shared_ptr<SensorPipe>>
      sensorPipes_;
  // key: SensorId, value: sharable SensorExternalIspPipe instance
  // schema: EXT_ISP_RAW_PIPELINE, EXT_ISP_YUV_PIPELINE
  std::unordered_map<isp7::SensorId, std::shared_ptr<SensorExternalIspPipe>>
      sensorExternalIspPipes_;
  // key: RawPipe Id, value: sharable RawPipe instance
  std::unordered_map<uint32_t, std::shared_ptr<RawPipe>>
      rawPipes_;

  mutable std::mutex pipeStreamsLock_;
  // a map that tells the sensor-to-Pipestream relationship
  // NOTE: under some use cases (e.g. PDAF), there exist at lease two
  // PipeStream instances for a sensor.
  using SensorToPipeStream = std::unordered_map<
      isp7::SensorId,
      std::unordered_map<ChannelId, std::shared_ptr<PipeStream>>>;
  SensorToPipeStream boundPipeStreams_;

  // a map that tells the m2m-to-Pipestream relationship
  using M2mToPipeStream = std::unordered_map<int32_t,
      std::shared_ptr<PipeStream>>;
  M2mToPipeStream boundM2mPipeStreams_;
  // TODO(MTK): replace with hash table (key: engine prefix)
  std::deque<std::shared_ptr<PipeStream>> sparePipeStreams_;

  std::unordered_map<isp7::SensorId, vector<uint32_t>> sensorModeStorage_;
  std::unordered_map<isp7::SensorId, NSCam::MSize> coreInputSizePool_;
  std::unordered_map<uint32_t, NSCam::MSize> rawPipeCoreInputSizePool_;
  uint32_t max_pdo_size_;
  uint32_t max_pdi_size_;

  using SensorToBatchBufferAmount = std::unordered_map<isp7::SensorId,
        std::unordered_map<ChannelId, uint32_t>>;
  SensorToBatchBufferAmount batchBufferAmount_;
  std::unordered_map<isp7::SensorId, std::unordered_map<uint32_t,
      struct mtk_sensor_static_param>> sensorStaticInfo_;

  /* TODO: support libcamera V4L2 utils */
  std::unique_ptr<MtkCameraV4L2API> mtkV4l2Cam_;
  uint8_t bufNum_ = 16;

  int mediaIdx_;  // /dev/media<dev>
  bool mIsBufferDumpEnable = false;
  bool mIsAfDumpEnable = false;
  bool mIsDumpFolderExist = false;
  bool mUseExternalIsp = false;
  bool mLogdEn = false;
  bool mAssertionEn = false;
  bool mTimeTrackingEn = NSCam::Utils::Properties::property_get_int32(
      "vendor.debug.camera.pipemgr.timeTracking", 0) == 1;

  // a flag that records whether the Camera Control Daemon (CCD)
  // is initialized or not.
  bool mIsCCDLaunched = false;

  // a flag that records whether any request is enqueued
  std::atomic<bool> haveEnqueued_ {false};

  // a flag indicate whether V4L2_EVENT_ERROR has happened or not
  std::atomic<bool> hasErrorRaised_ {false};

  // Dynamic count the number of supportted sensor
  uint32_t numSupportSensor;

  void releaseResources();
  void setPipeMgr(std::shared_ptr<PipeMgr> pipemgr);
  std::shared_ptr<ISensorPipe> createSensorPipeLocked(
      uint32_t sensorId, int32_t openId,
      SensorPipe::SensorToSensorInterfacePair* sensorToSeninf = nullptr);
  std::shared_ptr<ISensorPipe> createSensorExternalIspPipeLocked(
      uint32_t sensorId, int32_t openId,
      SensorPipe::SensorToSensorInterfacePair* sensorToSeninf = nullptr);
  std::shared_ptr<IRawPipe> createRawPipeLocked(
      uint32_t const& rawPipeId);
  std::shared_ptr<IPipelineDeployment> getPipeline(
    uint32_t sensorId, ChannelId channelId = CHANNEL_ID_IMG0);
  std::shared_ptr<IPipelineDeployment> getM2mPipeline(uint32_t rawPipeId);
  uint32_t getBatchBufferAmount(uint32_t sensorId, ChannelId channelId);
  uint32_t getRawPad(uint32_t nodeId);
  uint32_t getSvPad(uint32_t nodeId);
  uint32_t getImageFormat(uint32_t pixelFormat);
  uint32_t getPixelFormat(uint32_t imageFormat);
  CamsysTopology buildCamsysTopology(const SensorPipe& sensorPipe,
    const PipeStream& pipeStream, const ChannelId& channelId);

  int32_t launchCcdLocked();
  int32_t allocateRequest();
  EPipeMgr recycle(int32_t requestFd, bool skipReinitRequest = false);
  int32_t queueRequest(int32_t fd);
  int32_t queryPadFormats(unsigned int pad,
                          SharedMediaEntity Entity,
                          std::vector<uint32_t>& formats);
  int32_t getSensorMbusCode(uint32_t sensorScenario, uint32_t sensorId);
  int32_t setMetaSize(const ChannelId& id, const SensorInfo& info,
    struct v4l2_subdev_format& format);
  int32_t setExposure(uint32_t sensorId,
                      PipeStream& pipeStream,
                      struct mtk_sensor_driver_control& setting,
                      const struct mtk_cam_scen& scen,
                      int32_t requestFd = -1);
  int32_t getControl(SharedMediaEntity subDevEntity,
                     uint32_t controlId,
                     uint64_t& controlValue);
  int32_t getControl(SharedMediaEntity subDevEntity,
                     struct v4l2_ext_control* ext_control);
  int32_t tryControl(SharedMediaEntity subDevEntity,
                     uint32_t controlId,
                     uint64_t& controlValue,
                     bool isDefault = false);
  int32_t tryControl(SharedMediaEntity subDevEntity,
                     struct v4l2_ext_control* ext_control,
                     bool isDefault = false);
  int32_t setControl(SharedMediaEntity subDevEntity,
                     SensorControl& control,
                     bool isDefault,
                     bool immediate,
                     bool verbose = false);
  int32_t setControl(SharedMediaEntity subDevEntity,
                     struct v4l2_ext_control* ext_control,
                     int32_t requestFd = -1);
  int32_t getFrameIntervals(SharedMediaEntity Entity,
                            struct v4l2_subdev_frame_interval& frameInterval);
  int32_t setFrameInterval(SharedMediaEntity Entity,
                           struct v4l2_subdev_frame_interval& frameInterval);
  int32_t setFrameInterval(SharedMediaEntity Entity,
                            struct v4l2_subdev_format& Format,
                            uint32_t fps);
  int32_t setSensorSeamlessScenarios(SharedMediaEntity const& Entity,
                                     std::vector<uint32_t> scenarios);
  EPipeMgr setRawPath(
    SharedMediaEntity entity, MainStreamPathControl pathControl,
    int32_t requestFd = -1);
  int32_t setFormat(SharedMediaEntity subDevEntity,
                    struct v4l2_subdev_format& format,
                    std::string* debugMsg = nullptr);
  int32_t queryCapability(SharedMediaEntity videoDevEntity);
  int32_t enumFrameSize(SharedMediaEntity videoDevEntity,
                        struct v4l2_frmsizeenum& framSize);
  int32_t getFormat(SharedMediaEntity videoDevEntity, V4L2Format& fmt);
  int32_t tryFormat(SharedMediaEntity videoDevEntity, V4L2Format& v4l2_fmt);
  int32_t setFormat(SharedMediaEntity videoDevEntity, V4L2Format& v4l2_fmt);
  int32_t setCrop(SharedMediaEntity videoDevEntity,
                  struct v4l2_selection& crop);
  enum v4l2_buf_type getBufType(SharedMediaEntity videoDevEntity);
  int32_t setupBuffer(V4L2VideoNode& videoNode,
                      const struct media_entity_desc& entityDesc,
                      enum v4l2_memory memoryType,
                      V4L2BufferPool& pool);
  int32_t unmapBuffer(SharedMediaEntity entity, std::vector<void*> mappedBuf);
  int32_t releaseBuffer(V4L2VideoNode& videoNode,
                        const struct media_entity_desc& entityDesc,
                        enum v4l2_memory memoryType);
  int32_t subscribeEvent(
      V4L2Device& subDevice,
      const struct media_entity_desc& entityDesc,
      int event);
  int32_t unsubscribeAllEvents(PipeStream& pipeStream);
  int32_t unsubscribeEvent(
      V4L2Device& subDevice,
      const struct media_entity_desc& entityDesc,
      int event);
  int32_t start(uint32_t sensorId, ChannelId channelId);
  int32_t stop(uint32_t sensorId,
    ChannelId channelId, StopPhase phase, StopOption opt);
  int32_t startRawPipe(uint32_t RawPipeId);
  int32_t stopRawPipe(uint32_t RawPipeId, StopPhase phase, StopOption opt);
  int32_t streamOn(
    V4L2VideoNode& videoNode, const struct media_entity_desc& entityDesc);
  int32_t streamOff(
    V4L2VideoNode& videoNode, const struct media_entity_desc& entityDesc);
  int32_t streamOn(std::shared_ptr<PipeStream> pipeStream);
  int32_t streamOff(std::shared_ptr<PipeStream> pipeStream, bool release);
  std::shared_ptr<PipeStream> bindLocked(isp7::SensorId sensorId,
    uint32_t pipelineSchema, ChannelId channelId,
    EngineType engineType, const uint64_t kfBufferSize);
  std::shared_ptr<PipeStream> bindLocked(int32_t m2mId, EngineType engineType,
                                         const uint64_t kfBufferSize);
  int32_t needSparePipe(
                    std::shared_ptr<ICamsysDeployment> const& futureDeployment);
  void trySparePipe(std::shared_ptr<ICamsysDeployment> const& futureDeployment,
                    int32_t requestFd = -1);

  int32_t tryBuildSensor(PipelineDeployment& pipeline,
                         struct v4l2_subdev_format& format,
                         PipelineDeployStatus& buildStatus);
  int32_t tryBuildPipeline(PipelineDeployment& pipeline,
                           struct v4l2_subdev_format& format,
                           bool m2m,
                           ICamsysDeployment& resultDeployment,
                           int32_t& resourceStatus,
                           PipelineDeployStatus& buildStatus);
  int32_t tryBuildPipeline(PipelineDeployment& m2mPipeline,
                           ICamsysDeployment& resultDeployment,
                           int32_t& resourceStatus,
                           PipelineDeployStatus& buildStatus);

  int32_t configSensor(PipelineDeployment& pipeline,
                       struct v4l2_subdev_format& format);
  int32_t configPipeline(struct v4l2_subdev_format& format,
                         PipelineDeployment& pipeline,
                         int32_t requestFd,
                         bool m2m,
                         PipelineDeployStatus& configureStatus);
  int32_t configPipeline(PipelineDeployment& m2mPipeline,
                         int32_t requestFd,
                         PipelineDeployStatus& configureStatus);

  char* CurrentTime(char* timeString);
  char* CurrentTimeUsec(char* timeString);
  int32_t rawpipeHdrExposureAmount(uint32_t rawPipeId);

  int32_t updateRawResource(PipeStream& pipeStream, int32_t requestFd);

  int32_t tryPDEInformation(SharedMediaEntity subDevEntity, PDEInfo &pdeinfo);
  int32_t configPDEInformation(SharedMediaEntity subDevEntity,
                               PDEInfo &pdeinfo);
  int32_t getPDEInformation(SharedMediaEntity subDevEntity, PDEInfo &pdeinfo,
                            int link_state);
  std::shared_ptr<SensorPipe> getSensorPipe(
    uint32_t sensorId,
    uint32_t pipelineSchema);

  bool isBufferDumpEnable(bool getprop = false);
  bool isDumpFolderExist();
  bool isAfDumpEnable();
  bool isBatchTimeEnable();
  bool isAssertionEnable() const;

  bool saveBufToFile(char const* const fname,
                     uint8_t* const buf,
                     uint32_t const size);

  void dumpBuffer(std::string const& entityName,
                  std::shared_ptr<V4L2VideoNode> const& videoNode,
                  std::vector<void*> const& mapBuf,
                  int outBufIndex);

  void dumpBoundPipeStreams() const;
  void dumpBoundPipeStreamsLocked() const;
  void dumpSparePipeStreams() const;
  void dumpSparePipeStreamsLocked() const;

  const std::string CONFIGURE     = "configure";
  const std::string TRY_BUILD     = "tryBuild";
  const std::string USER_SETTING  = "user setting";
  const std::string DRIVER_REPORT = "driver report";
  static void printResourceV2(const string& prefix, const string& type,
                            const char* name, const int32_t sensorId,
                            uint32_t sensorScenario,
                            uint32_t worstSensorScenario,
                            const struct mtk_cam_resource_v2& resource,
                            const int32_t requestFd = -1);
};  // class PipeMgr

}  // namespace isp7
}  // namespace pipemgr
}  // namespace camsys
}  // namespace NSCam

#endif  // HW_CAMSYS_PIPE_MGR_ISP7S_INCLUDE_INTERNAL_MTKCAM_CORE_HW_CAMSYS_PIPE_MGR_ISP7S_PIPEMGR_H_
