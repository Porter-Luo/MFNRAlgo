/*
 * Copyright (C) 2020 MediaTek Inc.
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

#ifndef INCLUDE_MTKCAM_CORE_HW_CAMSYS_PIPE_MGR_ISP7_PIPECONFIG_H_
#define INCLUDE_MTKCAM_CORE_HW_CAMSYS_PIPE_MGR_ISP7_PIPECONFIG_H_

#include <mtkcam-core/hw/camsys/pipe_mgr/isp7/Error.h>
#include <mtkcam-core/hw/camsys/pipe_mgr/isp7/FrameJob.h>
#include <mtkcam-core/hw/camsys/pipe_mgr/isp7/MetaData.h>
#include <mtkcam-core/hw/camsys/pipe_mgr/isp7/RawResourceV2.h>

#include <mtkcam-interfaces/def/UITypes.h>
#include <mtkcam-interfaces/hw/camsys/pipe_mgr/PipeMgrDefs.h>
#include <mtkcam-interfaces/utils/std/TypeTraits.h>
#include <mtkcam-interfaces/hw/camsys/pipe_mgr/ChannelId.h>

#include <imgsensor-user_vnd.h>
#include <kd_camera_feature.h>
#include <kd_imgsensor_define_v4l2_vnd.h>
#include <video/mtk_camera-v4l2-controls-common.h>

#include <optional>
#include <memory>
#include <utility>
#include <vector>
#include <string>
#include <unordered_map>

namespace NSCam {
namespace camsys {
namespace pipemgr {
namespace isp7 {
namespace MWFormat {
/**
 * Exposure order.
 * Short exposure first or long exposure first.
 *
 * Since ISP7S
 */
enum mtk_cam_exp_order {
  MTK_CAM_EXP_SE_LE,
  MTK_CAM_EXP_LE_SE,
  MTK_CAM_EXP_SE_ME_LE,
  MTK_CAM_EXP_LE_ME_SE,
};

/**
 * Frame order.
 * Bayer or W channel first.
 *
 * Since ISP7S
 */
enum mtk_cam_frame_order {
  MTK_CAM_FRAME_BAYER_W,
  MTK_CAM_FRAME_W_BAYER,
};

// default value of field of raw resource struct
#define MTK_CAM_RESOURCE_DEFAULT 0xFFFF

/**
 * HDR exposure timestamp for boot and mono from long exposure to
 * short exposure.
 *
 * Since ISP7.1
 */
struct mtk_cam_hdr_timestamp_info {
  __u64 le;
  __u64 le_mono;
  __u64 ne;
  __u64 ne_mono;
  __u64 se;
  __u64 se_mono;
};
}  // namespace MWFormat

using isp7::mtk_cam_front_end_setting;

/**
 * Engine type preference for a single stream
 *
 * It is declared as bit mask.
 *
 * An engine preference of RAW and MRAW will be: (1 << RAW | 1 << MRAW).
 *
 * Default value is RAW only.
 */
enum EngineType {
  RAW,
  MRAW,
  CAMSV,
  CAMSVx2,
};

/**
 * Binary split preference (optional)
 *
 * It is just a preference for bin split on/off, camsys resource controller
 * will calculate the throuput according to the preference.
 *
 * If BIN_OFF is set, camsys driver will not consider to turn on BIN.
 * If BIN_ON is set, camsys will turn on BIN only when it is over spec.
 *
 * Bin split makes lower quality image for throughput trade-off.
 *
 * Default value is auto.
 */
enum BinSwitch {
  BIN_AUTO      = 0,
  BIN_OFF       = BIN_AUTO,
  BIN_ON        = (1 << 0),
  CBN_2X2_ON    = (1 << 4),
  CBN_3X3_ON    = (1 << 5),
  CBN_4X4_ON    = (1 << 6),
  QBND_ON       = (1 << 8)
};

/**
 * Frame Sync Contorl (optional)
 *
 * If FRAME_SYNC_OFF is set, turn off frame sync functionality.
 *
 * If FRAME_SYNC_ON_NORMAL / FRAME_SYNC_ON_ASYNC is set,
 * turn on frame sync functionality with async/normal mode.
 *
 * User can specify to align SE/LE through FRAME_SYNC_ALN_SE / FRAME_SYNC_ALN_LE
 * under multi-exposure circumstances.
 *
 * Default value is no control (NO_CTRL), which means pipemgr will not set any
 * IOCTL to kernel.
 *
 * Value of enum align definiton of frame-sync driver.
 * Refer to /device/mediatek/common/kernel-headers/imgsensor-user_vnd.h
 * for more information.
 */
enum FrameSyncSwitch : uint32_t {
  FRAME_SYNC_OFF        = FS_SYNC_TYPE_NONE,   /* bitfield: 0000 0000 0000*/
  FRAME_SYNC_ON_NORMAL  = 0x1,                 /* bitfield: 0000 0000 0001*/
  FRAME_SYNC_ON_ASYNC   = FRAME_SYNC_ON_NORMAL | FS_SYNC_TYPE_ASYNC_MODE,
                                               /* bitfield: 0001 0000 0001*/
  FRAME_SYNC_ON_MASK    = FRAME_SYNC_ON_NORMAL,
  FRAME_SYNC_ALN_LE     = FS_SYNC_TYPE_LE,     /* bitfield: 0000 0000 1000*/
  FRAME_SYNC_ALN_SE     = FS_SYNC_TYPE_SE,     /* bitfield: 0000 0001 0000*/
  NO_CTRL               = 0x800,               /* bitfield: 1000 0000 0000*/
};

/**
 * Frontal resizer ratio preference (optional)
 *
 * It is just a preference for frontal resizer ratio, camsys resource
 * controller will calculate the throuput according to the preference.
 *
 * FRZ ratio can be 0~100%.
 * 70 means allow 70% * 70% = 49%~100%.
 *
 * Since FRZ will shrink image size so if the ratio is 100% that means no
 * resizing is needed.
 *
 * @deprecated since ISP7
 */
enum FrzRatioLimit {
  FRZ_RATIO_AUTO = 0,
  FRZ_RATIO_MIN = 70,
  FRZ_RATIO_MAX = 95,
  FRZ_OFF = 100,  // FRZ is off
};

/**
 * Resource Strategy
 * This is about resource strategy preference for camsys resource controller.
 *
 * The prefix character means different priority preference:
 * Q: Quality (image quality)
 * P: Power (power consumption)
 * R: Resource (camsys resource consumption)
 *
 * Default value is STRAT_DEFAULT which means let resource controller handle
 * it by priority order (from highest to the lowest):
 * Quality -> Resource -> Power.
 *
 * @note Ref. to camsys driver resource_strategy_id
 * @deprecated since ISP7S
 */
enum ResourceStrategy {
  RESOURCE_STRATEGY_QPR = 0,
  RESOURCE_STRATEGY_PQR,
  RESOURCE_STRATEGY_RPQ,
  RESOURCE_STRATEGY_QRP,
  RESOURCE_STRATEGY_NUMBER,
  STRAT_DEFAULT = RESOURCE_STRATEGY_QRP,
};

/**
 * pixel mode
 * For configuration of sensor interface/RAW timing generator's pixel mode.
 */
enum PixelMode : uint8_t {
  ONE = 0,
  TWO = 1,
  FOUR = 2,
  EIGHT = 3,
};

/**
 * Sensor mode
 * For configuration of test pattern or normal image output flow.
 */
enum SensorMode {
  TEST_PATTERN,
  NORMAL,
  STAGGER_TEST_PATTERN,
  PDAF_TEST_PATTERN,
  EXT_ISP_TEST_PATTERN,
  RAW_AND_W_TEST_PATTERN,
};

/**
 * Sensor id
 *
 * NOTE: align with IHalSensor sensor id.
 * i.e. sensor id 0 means "sensor0"
 *
 * According to sensor driver definition:
 * 0,2,4,... present rear camera
 * 1,3,5,... present front camera
 */
enum SensorId {
  MAIN_CAM = IMGSENSOR_SENSOR_IDX::IMGSENSOR_SENSOR_IDX_MAIN,
  SUB_CAM = IMGSENSOR_SENSOR_IDX::IMGSENSOR_SENSOR_IDX_SUB,
  MAIN2_CAM = IMGSENSOR_SENSOR_IDX::IMGSENSOR_SENSOR_IDX_MAIN2,
  SUB2_CAM = IMGSENSOR_SENSOR_IDX::IMGSENSOR_SENSOR_IDX_SUB2,
  MAIN3_CAM = IMGSENSOR_SENSOR_IDX::IMGSENSOR_SENSOR_IDX_MAIN3,
  SUPPORT_SENSOR_AMOUNT,
  NO_SENSOR = 999,
};

/**
 * RAW format
 *
 * Pure or processed RAW format setting.
 */
enum RawFormat {
  PURE_RAW = 0,   // Pure raw
  PROCESSED_RAW,  // Processed raw
};

/**
 * M-Stream mode by orientation
 */
enum MstreamOrientation {
  MSTREAM_OFF,
  MSTREAM_ORIENT_NE_SE,
  MSTREAM_ORIENT_SE_NE,
};

/**
 * AIS mode by orientation
 */
enum AisOrientation {
  AIS_OFF,
  AIS_ORIENT_AVG_BIN_TYPE_0,
  AIS_ORIENT_AVG_BIN_TYPE_1,
  AIS_ORIENT_AVG_BIN_TYPE_2,
  AIS_ORIENT_WEIGHTED_AVG_BIN_TYPE_0,
  AIS_ORIENT_WEIGHTED_AVG_BIN_TYPE_1,
  AIS_ORIENT_WEIGHTED_AVG_BIN_TYPE_2,
  AIS_ORIENT_MAX_BIN_TYPE_0,
  AIS_ORIENT_MAX_BIN_TYPE_1,
  AIS_ORIENT_MAX_BIN_TYPE_2,
};

/**
 * Job state
 */
enum JobState {
  // Some data info is done, for priority deque
  JOB_UNDONE,
  // All the data info is done
  JOB_DONE,
  // Maybe deque fail or other operation error
  JOB_ERR,
};

/**
 * PDInfo (deprecated since ISP7SP)
 *
 * @pdo_max_size: the max required memory size for pd point output
 * @pdi_max_size: the max required memory size for pd table
 * @table_offset: the offset of pd table in the meta_cfg
 */
struct PDEInfo {
  bool supported = false;
  uint32_t pdo_max_size = 0;
  uint32_t pdi_max_size = 0;
  uint32_t table_offset = 0;
  uint32_t meta_cfg_size = 0;
  uint32_t meta_0_size = 0;
};

/**
 * PDESize
 *
 * @pdo_max_size: the max required memory size for pd point output
 * @pdi_max_size: the max required memory size for pd table
 */
struct PDESize {
  uint32_t pdo_max_size = 0;
  uint32_t pdi_max_size = 0;
};

/**
 * Stagger Path
 */
enum HardwareMode : uint8_t {
  HARDWARE_MODE_DEFAULT = 0,
  HARDWARE_MODE_ON_THE_FLY = 1,
  HARDWARE_MODE_DCIF = 2,
};

/**
 * Sensor configuration
 *
 * @id: sensor id
 * @size: sensor output, seninf input/output and stream hub input image size
 * @metaSize: sensor meta output size
 * @pixelMode: stream pixel mode
 * @sensorScenario: sensor scenario by IHalSensor.h, e.g. preview/capture
 * , used to get the media bus format code.
 * @worstSensorScenario: the worst-case sensor scenario for CAMSYS driver to
 * calculate the necessary CAMSYS resource. When its value is not
 * SENSOR_SCENARIO_ID_NONE, it means that there exists
 * the worst sensor scenario.
 * If its value is SENSOR_SCENARIO_ID_NONE, sensorScenario is used for resource
 * calculation.
 * @seamlessScenarios: sensor scenario support list for seamless switch.
 * For IPipeMgr::tryBuild(), PipeMgr will find the worst pixel rate as
 * the result pipeline setting if seamlessScenarios is not empty.
 * @fps: sensor frame rate
 * @batchNum: burst number of frame for subsample like SMVR
 * @bypass: true to save sensor configuration time (especially i2c control)
 * @mstreamMode: mstream mode with NE_SE or SE_NE orientation
 * @pdeInfo: the PDE sensor information
 * @sensorRawFmt: corresponding sensor output data pattern for given
 *                `sensorScenario` mode. Valid after ISP7SP.
 */
struct SensorInfo {
  uint32_t id = NO_SENSOR;
  NSCam::MSize size;
  NSCam::MSize metaSize[CHANNEL_ID_MAX];
  SensorMode sensorMode;
  uint32_t sensorScenario =
    SENSOR_SCENARIO_ID_ENUM::SENSOR_SCENARIO_ID_NONE;
  uint32_t worstSensorScenario =
    SENSOR_SCENARIO_ID_ENUM::SENSOR_SCENARIO_ID_NONE;
  std::vector<uint32_t> seamlessScenarios;
  uint32_t fps;
  uint32_t batchNum = 1;
  uint32_t hsf_en = 0;
  bool bypass = false;
  MstreamOrientation mstreamMode = MSTREAM_OFF;
  PDEInfo pdeInfo;
  HardwareMode hwMode = HARDWARE_MODE_DEFAULT;
  bool isEnableHWDebug = false;
  AisOrientation aisMode = AIS_OFF;
  uint32_t sensorRawFmt = 0;
};

/**
 * Buffer pool for DMA node
 *
 * @bufNum: number of buffer
 * @mappedBufPool: a list of mapped buffer to use in userland
 * @dmaFdPool: ion buffer fd
 */
struct BufferPool {
 public:
  uint8_t bufNum;
  std::vector<void*> mappedBufPool;  // use of buffer dump
  std::vector<int> dmaFdPool;
  BufferPool() : bufNum(16) {}  // TODO(MTK): add API to configure buffer amount
};

/**
 * DMA node configuration structure
 *
 * @nodeId: DMA node id
 * @size: rectangle size dimension
 * @imageFormat: image format
 * @stride: single line buffer
 * @sizeImage: size of the image buffer under current format
 *    default 1 plane (subsample or multi-exposure)
 * @imageFormat: middleware image format
 * @rawFormat:: pure or processed RAW format setting
 * @pool: buffer pool for debug dump, user doesn't care
 * @ratio: (meta node only) configure output ratio in a cycle when subsample
 * @validFrame: (meta node only) configure N-th frame as valid when subsample
 */
struct StreamInfo {
  NodeId nodeId;
  NSCam::MSize size;
  uint32_t stride = 0;
  uint32_t sizeImage = 0;
  uint32_t imageFormat;
  RawFormat rawFormat;
  struct BufferPool pool;
  uint32_t ratio = 0;
  uint32_t validFrame = 0;
};

/**
 * CamsysDeployment try build result feedback code
 *
 * Note: bit shift
 * Both Resource and Node format change present as 1 << 0 | 1 << 1
 *
 * Try build status:
 * If return status < 0 means fatal error, procedure must start from beginning.
 * If return status > 0 means resource or node format result change.
 *
 * The initial result feedback code value is set to RESULT_ID_INIT_VALUE.
 *
 */
constexpr int RESULT_ID_INIT_VALUE = NSCam::toLiteral(EPipeMgr::NO_ERROR);
enum TryBuildFeedback {
  // e.g. Sensor size too large, check SensorInfo.
  RESULT_ID_RESOURCE_CHANGE = 0,
  // e.g. IMGO stride update, check StreamInfo.
  RESULT_ID_NODE_FORMAT_CHANGE,
  // e.g. Sensor format update, check SensorInfo.
  RESULT_ID_SENSOR_FORMAT_CHANGE,
  // e.g. Resource calculation: no state fulfill input parameter
  RESULT_ID_RESOURCE_CALCULATION_NO_FULFILL_STATE,
};

struct PipeJob {
  int64_t jobId_ = 0;
  int64_t syncId_ = -1;
  std::vector<DataInfo> node_data;
  int32_t requestFd_ = -1;
  struct MWFormat::mtk_cam_hdr_timestamp_info hdrTimeStamp = {};
  int timeoutMs = 0;  // timeout per video node in millisecond
  JobState job_state = JobState::JOB_UNDONE;
  int pollCounts = 0;
  int32_t hwDebugStatus = 0;

  /**
   * usage: reg dump filename, write this name to file if this value exist.
   * @version ISP7
   * @deprecated since ISP7S
   */
  std::string regDumpName_;
  /**
   * usage: reg dump data, write this value if exist.
   * @version ISP7S
   */
  std::optional<std::vector<unsigned char>> regDumpData_;
  /**
   * @brief Specify the CAMSYS hardware data path.
   *
   * For example, we can either bypass all hardware modules to get
   * an unprocessed data stream, choose some data stream processing
   * hardware modules by speficying AFTER_XXX, where [XXX] is
   * the CAMSYS hardware module, or opt for a fully processed main stream.
   */
  MainStreamPathControl port_selector { MainStreamPathControl::UNPROCESSED };
  APUStreamPathControl APU_port_selector_in
    { APUStreamPathControl::AFTER_SEP_R1 };
  APUStreamPathControl APU_port_selector_out
    { APUStreamPathControl::AFTER_SEP_R1 };
  BinSwitch binSwitch {BinSwitch::BIN_AUTO};

  PipeJob() = default;
  explicit PipeJob(int64_t jobId) : jobId_(jobId) {}
  int64_t getJobId() const { return jobId_; }
  int32_t getRequestFd() const { return requestFd_; }
  void setRequestFd(int32_t fd) { requestFd_ = fd; }
  void setJobId(int64_t jobId) { jobId_ = jobId; }
  void setSyncId(int64_t syncId) { syncId_ = syncId; }

 private:
  friend class PipeStream;
  friend class SensorPipe;
  friend class RawPipe;

  // the first element is true if the node is in the node data list
  // the second element is true if the first node with the same node ID
  // is updated by the camsys driver
  std::pair<bool, bool> isNodeUpdated(
    NodeId nodeId, ChannelId channelId) const {
    // find node if exists
    auto search = std::find_if(
      node_data.begin(), node_data.end(), [&](const auto& nodeData) {
        return (nodeData.id == nodeId) && (nodeData.channelId == channelId);
      });

    // return here if the node does not exist
    if (search == node_data.end())
      return { false, false };

    return { true, search->frame_done != BufferState::FRAME_UNDONE };
  }

  // get inflight node list of a job
  // a job is fully dequeued if the returned list is empty
  //
  // NOTE: since a job with batch mode contains multiple same node id,
  // only checks the first one's buffer state
  std::vector<NodeId> getInflightNodeIds() const {
    std::vector<NodeId> nodeList;

    // only checks the first one's buffer state
    auto lastNodeId = NodeId::NODE_ID_UNKNOWN;
    for (const auto& data : node_data) {
      if (data.id != lastNodeId &&
          data.frame_done == BufferState::FRAME_UNDONE)
        nodeList.push_back(data.id);

      lastNodeId = data.id;
    }

    return nodeList;
  }
};  // struct PipeJob

struct JobAvailableListener;
struct SensorPipeJob : public PipeJob {
  isp7::SensorId sensorId_ = NO_SENSOR;     // no sensor assigned
  isp7::mtk_cam_front_end_setting front_end_data;
  FrameSyncSwitch frameSync_ = NO_CTRL;     // no frame sync control

  SensorPipeJob() = default;
  explicit SensorPipeJob(int64_t jobId) { jobId_ = jobId; }

 private:
  friend class PipeStream;
  friend class SensorPipe;

  std::shared_ptr<JobAvailableListener> listener;
};  // struct SensorPipeJob

struct RawPipeJob : public PipeJob {
  uint32_t rawpipeid_ = 0;
  int64_t apuToken = -1;
  APUPath apuPath = APUPath::APU_NONE;

  RawPipeJob() = default;
  explicit RawPipeJob(int64_t jobId) { jobId_ = jobId; }

 private:
  friend class PipeStream;
  friend class RawPipe;

  std::shared_ptr<JobAvailableListener> listener;
};  // struct RawPipeJob

struct JobAvailableListener {
  virtual ~JobAvailableListener() = default;
  virtual void onJobAvailable() = 0;
};  // struct JobAvailableListener

/**
 * Pipeline Schema
 *
 * Note: apply bitwise OR to convey a pipeline schema.
 * For example:
 * 1. (IMAGER | AP_MIPI_DATA_RAW) means that
 *   a. the MIPI TX is from an imager and
 *   b. the MIPI data is Bayer format
 *
 * 2. (EXTERNAL_ISP | AP_MIPI_DATA_YUV) means that
 *   a. the MIPI TX is from an external ISP and
 *   b. the MIPI data is YUV format
 */
enum PipelineSchema : uint32_t {
  /* initial state */
  NONE                = 0x00000000U,
  /* MIPI data to the AP side is Bayer format */
  AP_MIPI_DATA_RAW    = 0x00000001U,
  /* MIPI data to the AP side is YUV format */
  AP_MIPI_DATA_YUV    = 0x00000002U,
  AP_MIPI_DATA_MASK   = 0x0000000FU,
  /* MIPI TX is from an imager */
  IMAGER              = 0x00000010U,
  /* MIPI TX is from an external ISP */
  EXTERNAL_ISP        = 0x00000020U,
  EXTERNAL_MASK       = 0x000000F0U,
};

// handy constexpr variables
constexpr uint32_t PIPELINE_MASK =
  (PipelineSchema::EXTERNAL_MASK | PipelineSchema::AP_MIPI_DATA_MASK);
constexpr uint32_t SENSOR_RAW_PIPELINE =
  (PipelineSchema::IMAGER | PipelineSchema::AP_MIPI_DATA_RAW);
constexpr uint32_t SENSOR_YUV_PIPELINE =
  (PipelineSchema::IMAGER | PipelineSchema::AP_MIPI_DATA_YUV);
constexpr uint32_t EXT_ISP_RAW_PIPELINE =
  (PipelineSchema::EXTERNAL_ISP | PipelineSchema::AP_MIPI_DATA_RAW);
constexpr uint32_t EXT_ISP_YUV_PIPELINE =
  (PipelineSchema::EXTERNAL_ISP | PipelineSchema::AP_MIPI_DATA_YUV);

/**
 * Behavior option for user to control on stream off
 */
enum StopOption : uint8_t {
  KEEP_LINK_AND_BUF = 0,   /* Keep both link and buffer */
  KEEP_LINK_ONLY    = 1,   /* Keep link but detach buffer */
  RELEASE_ALL       = 2,   /* Unbind link and detach buffer */
};

/**
* Dynamic meta buffer size query parameter
*
* @sensor_width: sensor width
* @sensor_height: sensor height
* @bin_type: ref. enum mtk_cam_bin
* @isRGBW: is RGBW enable
* @isPD: is PD enable
* @isCAC: is CAC enable
* @min_meta_cfg_size: calculated size of meta cfg
* @min_meta0_size: calculated size of meta-0
* @min_meta1_size: calculated size of meta-1
* @cac_w: calculated size of cac width
* @cac_h: calculated size of cac height
* @caci_size: calculated size of caci
*/
struct mtk_cam_dynamic_metadata_params {
  // input
  __u32 sensor_width = 0;
  __u32 sensor_height = 0;
  __u8 bin = 0;
  bool isRGBW = false;
  bool isPD = false;
  bool isCAC = false;

  // output
  __u32 min_meta_cfg_size = 0;
  __u32 min_meta0_size = 0;
  __u32 min_meta1_size = 0;
  __u32 cac_w = 0;
  __u32 cac_h = 0;
  __u32 caci_size = 0;
};

using DynamicMetaParams = struct mtk_cam_dynamic_metadata_params;

}  // namespace isp7
}  // namespace pipemgr
}  // namespace camsys
}  // namespace NSCam

#endif  // INCLUDE_MTKCAM_CORE_HW_CAMSYS_PIPE_MGR_ISP7_PIPECONFIG_H_
