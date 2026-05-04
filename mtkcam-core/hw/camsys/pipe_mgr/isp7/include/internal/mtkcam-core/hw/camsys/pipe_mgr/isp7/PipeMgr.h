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

#ifndef HW_CAMSYS_PIPE_MGR_ISP7_INCLUDE_INTERNAL_MTKCAM_CORE_HW_CAMSYS_PIPE_MGR_ISP7_PIPEMGR_H_
#define HW_CAMSYS_PIPE_MGR_ISP7_INCLUDE_INTERNAL_MTKCAM_CORE_HW_CAMSYS_PIPE_MGR_ISP7_PIPEMGR_H_

#include <unistd.h>

#include <internal/mtkcam-core/hw/camsys/pipe_mgr/isp7/PipeMgrDefs.h>
#include <internal/mtkcam-core/hw/camsys/pipe_mgr/isp7/SensorPipe.h>
#include <internal/mtkcam-core/hw/camsys/pipe_mgr/isp7/SensorExternalIspPipe.h>
#include <internal/mtkcam-core/hw/camsys/pipe_mgr/isp7/RawPipe.h>
#include <internal/mtkcam-core/hw/camsys/pipe_mgr/isp7/Types.h>
#include <imgsensor-user_vnd.h>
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

#define VHDR_DRV_EXPOSURE 3
#define OFFLINE_M2M_MASK 0x00000100
#define HDR_MEMORY_SAVING_MASK 0x00002000

/**
 * RAW engine feature ID
 *
 * Map to V4L2_CID_MTK_FEATURE in kernel driver
 * FIXME(MTK): shrink by fixed sensor exposure order
 * TODO(MTK): move to kernel driver userspace header
 */
enum EFeatureId : int64_t {
  /* the default setting and shared by stagger and mstream 1-exposure control */
  NORMAL_FEATURE                  = (0  << 0),
  /* 2- or 3-exposure HDR with sensor frame output overlapped.
   * streaming HDR is achieved by hardware fusion module.
   * capture HDR is achieved by either hardware or software fusion algorithm.
   * their suffix is named after the exposure order:
   * LE is short for Long Exposure Frame
   * ME is short for Medium Exposure Frame
   * SE is short for Short Exposure Frame */
  STAGGER_2_EXPOSURE_LE_SE        = (1  << 0),
  STAGGER_2_EXPOSURE_SE_LE        = (2  << 0),
  STAGGER_3_EXPOSURE_LE_ME_SE     = (3  << 0),
  STAGGER_3_EXPOSURE_SE_ME_LE     = (4  << 0),
  /* 2-exposure HDR with double sensor frame rate.
   * streaming HDR is achieved by hardware fusion module.
   * capture HDR is achieved by either hardware or software fusion algorithm.
   * their suffix is named after the exposure order:
   * NE is short for Normal Exposure Frame
   * SE is short for Short Exposure Frame */
  MSTREAM_NE_SE                   = (5  << 0),
  MSTREAM_SE_NE                   = (6  << 0),
  VHDR_MASK                       = (15 << 0),
  /* Slow Motion Video Recording
   * 2-, 4-, 8-, 16-, 32- subsampling is a technique for
   * fixed rate 3A calculation. */
  HIGHFPS_2_SUBSAMPLE             = (1  << 4),
  HIGHFPS_4_SUBSAMPLE             = (2  << 4),
  HIGHFPS_8_SUBSAMPLE             = (3  << 4),
  HIGHFPS_16_SUBSAMPLE            = (4  << 4),
  HIGHFPS_32_SUBSAMPLE            = (5  << 4),
  HIGHFPS_MASK                    = (15 << 4),
  /* Offline Memory-to-Memory (M2M) for On Device Tuning (ODT) */
  OFFLINE_M2M                     = (1  << 8),
  /* Offline Memory-to-Memory (M2M) for post-processing usage */
  PURE_OFFLINE_M2M                = (1  << 9),
  M2M_MASK                        = (15 << 8),
  /* Offline Memory-to-Memory (M2M) multiplexed among multiple sensor sources
   * NOTE: in this mode, the hardware engine is fully controlled by
   * CAMSYS kernel driver without userpsace intervention */
  TIMESHARE_GROUP_ID_1            = (1  << 12),
  /* Offline Memory-to-Memory (M2M) for HDR ready fusion result */
  HDR_MEMORY_SAVING               = (1  << 13),
  EXT_ISP_CUS_1                   = (1  << 14),
  EXT_ISP_CUS_2                   = (2  << 14),
  WITH_W_CHANNEL                  = (1  << 16),
  AIS_AVG_BIN_TYPE_0              = (1  << 20),
  AIS_AVG_BIN_TYPE_1              = (2  << 20),
  AIS_AVG_BIN_TYPE_2              = (3  << 20),
  AIS_WEIGHTED_AVG_BIN_TYPE_0     = (4  << 20),
  AIS_WEIGHTED_AVG_BIN_TYPE_1     = (5  << 20),
  AIS_WEIGHTED_AVG_BIN_TYPE_2     = (6  << 20),
  AIS_MAX_BIN_TYPE_0          = (7  << 20),
  AIS_MAX_BIN_TYPE_1          = (8  << 20),
  AIS_MAX_BIN_TYPE_2          = (9  << 20),
};

/**
 * AE algo-aligned multi-exposure order definition
 *
 * Order starts from longer to shorter exposure.
 */
enum class EMultiExposure : int {
  L_EXPOSURE,
  M_EXPOSURE,  // Normal or Medium
  S_EXPOSURE,
  SS_EXPOSURE,
  SSS_EXPOSURE,
  MAX_EXPOSURE_NUM,
};

/**
 * divide stop flow into two phases due to links could
 * be merely disabled after all video nodes stopped
 */
typedef enum {
  SP_STREAM_OFF = 0,
  SP_UNBIND,
} StopPhase;

/**
 * Sensor control setting
 *
 * @id: control item name
 * @value: expected control value
 */
struct SensorControl {
  uint32_t id = 0;
  int64_t value = 0;
  int32_t request_fd = -1;
};

/* param and structural data */

/**
 * Simultaneous Amount of multiple stream
 * @note Will enlarge it if more streams are supported in the future.
 */
// TODO(MTK): check if can deprecate this definition and replace it with
// the amount of PipeStream of RAW engine type
static const int RAW_STREAM_NUM = 2;

/**
 * Default image stream maximun width
 */
static const int DEFAULT_MAX_MAIN_STREAM_WIDTH = 5376;
static const int DEFAULT_MAX_YUVO_WIDTH = 2560;
static const int DEFAULT_MAX_CRZO1_WIDTH = 2560;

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
    uint32_t pipelineSchema,
    ChannelId channelId, EngineType engineType);
  bool unbind(isp7::SensorId sensorId,
    ChannelId channelId,
    EngineType engineType, int32_t requestFd = -1);
  bool unbind(uint32_t m2mId);
  std::shared_ptr<PipeStream> bind(int32_t m2mId, EngineType engineType);
  std::shared_ptr<PipeStream> find(isp7::SensorId sensorId,
    ChannelId channelId);
  std::shared_ptr<PipeStream> find(EngineType engineType);
  std::shared_ptr<PipeStream> find(uint32_t m2mId);

  void dump() const;

 private:
  friend class SensorPipe;
  friend class SensorExternalIspPipe;
  friend class RawPipe;
  friend class PipeStream;
  friend class PipeCapability;
  friend class RequestLicenseMgr;

  // record the media entities of dynamic topology
  DeviceTopology deviceTopology_;

  std::shared_ptr<V4L2BufferPool> getBufPool(uint32_t sensorId, NodeId id);

  std::shared_ptr<RequestLicenseMgr> requestLicenseMgr_;

  const PipeMgrDefs kDefs_;
  std::shared_ptr<PipeMgr> pipemgr_;
  std::shared_ptr<ICamsysDeployment> camsysDeploy_;
  int32_t lastReqLicenseFd_;
  uint64_t lastSofTimeStamp_;
  std::mutex lock_;
  std::mutex pipeLock_;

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
  std::unordered_map<isp7::SensorId, int64_t> featureId_;
  std::unordered_map<uint32_t, EFeatureId> rawPipeFeatureId_;
  std::unordered_map<uint32_t, int64_t> pipeStreamFeatureId_;
  uint32_t max_pdo_size_;
  uint32_t max_pdi_size_;
  std::unordered_map<isp7::SensorId, uint32_t> sensorCapableExposureNum_;
  using SensorToBatchBufferAmount = std::unordered_map<isp7::SensorId,
        std::unordered_map<ChannelId, uint32_t>>;
  SensorToBatchBufferAmount batchBufferAmount_;

  /* TODO: support libcamera V4L2 utils */
  std::unique_ptr<MtkCameraV4L2API> mtkV4l2Cam_;
  uint8_t bufNum_ = 16;

  int mediaIdx_;  // /dev/media<dev>
  bool mIsBufferDumpEnable = false;
  bool mIsAfDumpEnable = false;
  bool mIsDumpFolderExist = false;
  bool mUseExternalIsp = false;
  bool mLogdEn;

  // a flag that records whether the Camera Control Daemon (CCD)
  // is initialized or not.
  bool mIsCCDLaunched = false;

  // a flag that records whether any request is enqueued
  std::atomic<bool> haveEnqueued_ {false};

  // Dynamic count the number of supportted sensor
  uint32_t numSupportSensor;

  // global P1 topology entity name lookup table.
  const MediaCtrl_P1Topology kCompleteTopology_ = {
      MEDIA_CONTROLLER_P1_Unused,
      kDefs_.mdev_name,
      kDefs_.hub_name,
      kDefs_.rawi2_source_name,
      kDefs_.tuning_source_name,
      kDefs_.tuning_sink1_name,
      kDefs_.tuning_sink2_name,
      kDefs_.tuning_sink3_name,
      kDefs_.ext_sink1_name,
      kDefs_.ext_sink2_name,
      kDefs_.ext_sink3_name,
      kDefs_.imgo_sink_name,
      kDefs_.yuvo1_sink_name,
      kDefs_.yuvo2_sink_name,
      kDefs_.yuvo3_sink_name,
      kDefs_.yuvo4_sink_name,
      kDefs_.yuvo5_sink_name,
      kDefs_.drzs4no1_sink_name,
      kDefs_.drzs4no2_sink_name,
      kDefs_.drzs4no3_sink_name,
      kDefs_.rzh1n2to1_sink_name,
      kDefs_.rzh1n2to2_sink_name,
      kDefs_.rzh1n2to3_sink_name,
      kDefs_.sv_imgo_1_sink_name,
      kDefs_.sv_imgo_2_sink_name,
      kDefs_.svhub_name,
      kDefs_.svhub_sink_name,
      kDefs_.mrawhub_name,
      kDefs_.mraw_tuning_source_name,
      kDefs_.mraw_tuning_sink1_name,
      kDefs_.fourth_seninf_name,
      kDefs_.sensor_name,
      kDefs_.sec_hub_name,
      kDefs_.sec_rawi2_source_name,
      kDefs_.sec_tuning_source_name,
      kDefs_.sec_tuning_sink1_name,
      kDefs_.sec_tuning_sink2_name,
      kDefs_.sec_tuning_sink3_name,
      kDefs_.sec_ext_sink1_name,
      kDefs_.sec_ext_sink2_name,
      kDefs_.sec_ext_sink3_name,
      kDefs_.sec_imgo_sink_name,
      kDefs_.sec_yuvo1_sink_name,
      kDefs_.sec_yuvo2_sink_name,
      kDefs_.sec_yuvo3_sink_name,
      kDefs_.sec_yuvo4_sink_name,
      kDefs_.sec_yuvo5_sink_name,
      kDefs_.sec_drzs4no1_sink_name,
      kDefs_.sec_drzs4no2_sink_name,
      kDefs_.sec_drzs4no3_sink_name,
      kDefs_.sec_rzh1n2to1_sink_name,
      kDefs_.sec_rzh1n2to2_sink_name,
      kDefs_.sec_rzh1n2to3_sink_name,
      kDefs_.sec_sv_imgo_1_sink_name,
      kDefs_.sec_sv_imgo_2_sink_name,
      kDefs_.sec_svhub_name,
      kDefs_.sec_svhub_sink_name,
      kDefs_.sec_mrawhub_name,
      kDefs_.sec_mraw_tuning_source_name,
      kDefs_.sec_mraw_tuning_sink1_name,
      kDefs_.seninf_name,
      kDefs_.sec_sensor_name,
      kDefs_.thd_hub_name,
      kDefs_.thd_rawi2_source_name,
      kDefs_.thd_tuning_source_name,
      kDefs_.thd_tuning_sink1_name,
      kDefs_.thd_tuning_sink2_name,
      kDefs_.thd_tuning_sink3_name,
      kDefs_.thd_ext_sink1_name,
      kDefs_.thd_ext_sink2_name,
      kDefs_.thd_ext_sink3_name,
      kDefs_.thd_imgo_sink_name,
      kDefs_.thd_yuvo1_sink_name,
      kDefs_.thd_yuvo2_sink_name,
      kDefs_.thd_yuvo3_sink_name,
      kDefs_.thd_yuvo4_sink_name,
      kDefs_.thd_yuvo5_sink_name,
      kDefs_.thd_drzs4no1_sink_name,
      kDefs_.thd_drzs4no2_sink_name,
      kDefs_.thd_drzs4no3_sink_name,
      kDefs_.thd_rzh1n2to1_sink_name,
      kDefs_.thd_rzh1n2to2_sink_name,
      kDefs_.thd_rzh1n2to3_sink_name,
      kDefs_.thd_sv_imgo_1_sink_name,
      kDefs_.thd_sv_imgo_2_sink_name,
      kDefs_.thd_svhub_name,
      kDefs_.thd_svhub_sink_name,
      kDefs_.thd_mrawhub_name,
      kDefs_.thd_mraw_tuning_source_name,
      kDefs_.thd_mraw_tuning_sink1_name,
      kDefs_.thd_seninf_name,
      kDefs_.thd_sensor_name,
      kDefs_.fourth_svhub_name,
      kDefs_.fourth_svhub_sink_name,
      kDefs_.fourth_mrawhub_name,
      kDefs_.fourth_mraw_tuning_source_name,
      kDefs_.fourth_mraw_tuning_sink1_name,
      kDefs_.fifth_seninf_name,
      kDefs_.fourth_sensor_name,
      kDefs_.fifth_svhub_name,
      kDefs_.fifth_svhub_sink_name,
      kDefs_.sec_seninf_name,
      kDefs_.fifth_sensor_name,
      kDefs_.sixth_svhub_name,
      kDefs_.sixth_svhub_sink_name,
      kDefs_.seventh_svhub_name,
      kDefs_.seventh_svhub_sink_name,
      kDefs_.eighth_svhub_name,
      kDefs_.eighth_svhub_sink_name,
      kDefs_.ninth_svhub_name,
      kDefs_.ninth_svhub_sink_name,
      kDefs_.tenth_svhub_name,
      kDefs_.tenth_svhub_sink_name,
      kDefs_.eleventh_svhub_name,
      kDefs_.eleventh_svhub_sink_name,
      kDefs_.twelfth_svhub_name,
      kDefs_.twelfth_svhub_sink_name,
      kDefs_.thirteenth_svhub_name,
      kDefs_.thirteenth_svhub_sink_name,
      kDefs_.fourteenth_svhub_name,
      kDefs_.fourteenth_svhub_sink_name,
      kDefs_.fifteenth_svhub_name,
      kDefs_.fifteenth_svhub_sink_name,
      kDefs_.sixteenth_svhub_name,
      kDefs_.sixteenth_svhub_sink_name,
  };

  void releaseResources();
  void setPipeMgr(std::shared_ptr<PipeMgr> pipemgr);
  std::shared_ptr<ISensorPipe> createSensorPipeLocked(
      uint32_t sensorId,
      SensorPipe::SensorToSensorInterfacePair* sensorToSeninf = nullptr);
  std::shared_ptr<ISensorPipe> createSensorExternalIspPipeLocked(
      uint32_t sensorId,
      SensorPipe::SensorToSensorInterfacePair* sensorToSeninf = nullptr);
  std::shared_ptr<IRawPipe> createRawPipeLocked(
      uint32_t const& rawPipeId);
  std::shared_ptr<IPipelineDeployment> createPipelineDeployment();
  void addPipeline(std::shared_ptr<ICamsysDeployment>& camsysdeploy,
                   std::shared_ptr<IPipelineDeployment> const& pipeline);
  std::shared_ptr<IPipelineDeployment> getPipeline(
    uint32_t sensorId, ChannelId channelId = CHANNEL_ID_IMG0);
  std::shared_ptr<IPipelineDeployment> getM2mPipeline(uint32_t rawPipeId);
  uint32_t getBatchBufferAmount(
    uint32_t sensorId, ChannelId channelId);
  uint32_t getRawPad(uint32_t nodeId);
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
                      bool fus_only,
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
                            uint32_t fps, bool active);
  int32_t setSensorSeamlessScenarios(SharedMediaEntity const& Entity,
                                     std::vector<uint32_t> scenarios);
  EPipeMgr setRawPath(
    SharedMediaEntity entity, MainStreamPathControl pathControl,
    int32_t requestFd = -1);
  EPipeMgr setBinSwitch(
    SharedMediaEntity entity, BinSwitch binSwitch, int32_t requestFd = -1);
  EPipeMgr setFrameSyncSwitch(
    SharedMediaEntity entity, FrameSyncSwitch frameSyncSwitch,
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
  int32_t enque(int32_t requestFd,
                uint32_t sensorId,
                EngineType engineType,
                NodeId nodeId,
                uint32_t bufFD);
  uint64_t deque(uint32_t sensorId,
                 EngineType engineType,
                 NodeId nodeId,
                 uint32_t& sequence);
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
    uint32_t pipelineSchema,
    ChannelId channelId, EngineType engineType);
  std::shared_ptr<PipeStream> bindLocked(int32_t m2mId, EngineType engineType);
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

  int32_t configSensor(std::shared_ptr<PipelineDeployment> pipeline,
                       int32_t requestFd,
                       struct v4l2_subdev_format& format);
  int32_t configPipeline(struct v4l2_subdev_format& format,
                         std::shared_ptr<PipelineDeployment> pipeline,
                         int32_t requestFd,
                         bool m2m,
                         PipelineDeployStatus& configureStatus);
  int32_t configPipeline(std::shared_ptr<PipelineDeployment> m2mPipeline,
                         int32_t requestFd,
                         PipelineDeployStatus& configureStatus);

  // NOTE: tuple member: CID, value, isDefault
  using TryControlTable = std::vector<std::tuple<uint32_t, uint64_t, bool>>;
  EPipeMgr tryResource(
    SharedMediaEntity engine, EngineType engineType,
    TryControlTable& controls);

  // NOTE: tuple member: CID, value, isDefault, immediate
  using ConfigureControlTable =
    std::vector<std::tuple<uint32_t, uint64_t, bool, bool>>;
  EPipeMgr configureResource(
    SharedMediaEntity engine, EngineType engineType,
    const ConfigureControlTable& controls);

  char* CurrentTime(char* timeString);
  char* CurrentTimeUsec(char* timeString);
  void setLastSofTime(uint64_t timestamp);
  uint64_t getLastSofTime();
  int32_t getLastRequestLicense();
  int32_t hdrExposureAmount(EFeatureId id);
  bool hdrFusionChange(uint32_t sensorId, bool isFusOnly);
  int32_t sensorHdrExposureAmount(uint32_t sensorId);
  int32_t rawpipeHdrExposureAmount(uint32_t rawPipeId);

  // TODO(MTK): refactor decideXXX() into a strategy module
  // status, featureId, the amount of stagger exposures
  using FeatureResult = std::tuple<int32_t, int64_t, uint32_t>;
  void decideFeature(int64_t featureId,
                     uint32_t sensorScenario,
                     std::shared_ptr<SensorPipe> sensorPipe,
                     const struct SensorInfo& sensorInfo,
                     bool m2m,
                     FeatureResult& result,
                     std::stringstream* debugMsg = nullptr);
  int64_t decideHdrFeature(int64_t featureId,
                           const struct mtk_stagger_info& staggerInfo,
                           const struct SensorInfo& sensorInfo,
                           std::stringstream* debugMsg = nullptr);
  int64_t decideHighFpsFeature(int64_t featureId,
                               uint32_t batchNum,
                               std::stringstream* debugMsg = nullptr);
  int64_t inline decideM2mFeature(int64_t featureId);
  int64_t decideSensorVcFeature(int64_t featureId,
                                SensorPipe& sensorPipe,
                                uint32_t sensorScenario,
                                const std::vector<uint32_t>& seamlessScenarios,
                                std::stringstream* debugMsg = nullptr) const;
  int64_t inline decideTimeSharedFeature(int64_t featureId);

  int32_t switchHdrFeature(uint32_t sensorId,
                           PipeStream& pipeStream,
                           int32_t targetExposure,
                           bool fus_only,
                           int32_t requestFd = -1);
  int32_t switchMstreamFeature(uint32_t sensorId,
                           PipeStream& pipeStream,
                           int32_t targetExposure,
                           bool fus_only,
                           int32_t requestFd = -1);
  int32_t updateRawResource(PipeStream& pipeStream, int32_t requestFd);

  int32_t tryPDEInformation(SharedMediaEntity subDevEntity, PDEInfo &pdeinfo);
  int32_t configPDEInformation(SharedMediaEntity subDevEntity,
                               PDEInfo &pdeinfo);
  int32_t getPDEInformation(SharedMediaEntity subDevEntity, PDEInfo &pdeinfo,
                            int link_state);
  std::shared_ptr<SensorPipe> getSensorPipe(
    uint32_t sensorId,
    uint32_t pipelineSchema);
  int getFeatureId(int featureId, uint32_t pipelineSchema);

  bool isBufferDumpEnable(bool getprop = false);
  bool isDumpFolderExist();
  bool isAfDumpEnable();
  bool isBatchTimeEnable();
  bool forcedTimesharedCamEnable();
  bool isHdrSensor(uint32_t sensorId);
  bool isMstream(uint32_t sensorId);
  bool isSlowMotion(uint32_t sensorId);
  bool isM2M(uint32_t sensorId);

  bool isHdrRawPipe(uint32_t rawPipeId);
  bool isMstreamRawPipe(uint32_t rawPipeId);

  bool saveBufToFile(char const* const fname,
                     uint8_t* const buf,
                     uint32_t const size);

  void dumpBuffer(std::string const& entityName,
                  std::shared_ptr<V4L2VideoNode> const& videoNode,
                  std::vector<void*> const& mapBuf,
                  int outBufIndex);

  const std::string CONFIGURE     = "configure";
  const std::string TRY_BUILD     = "tryBuild";
  const std::string USER_SETTING  = "user setting";
  const std::string DRIVER_REPORT = "driver report";
  static void printResource(const string& prefix, const string& type,
                            uint32_t sensorScenario,
                            uint32_t worstSensorScenario,
                            const struct mtk_cam_resource& resource);
};  // class PipeMgr

}  // namespace isp7
}  // namespace pipemgr
}  // namespace camsys
}  // namespace NSCam

#endif  // HW_CAMSYS_PIPE_MGR_ISP7_INCLUDE_INTERNAL_MTKCAM_CORE_HW_CAMSYS_PIPE_MGR_ISP7_PIPEMGR_H_
