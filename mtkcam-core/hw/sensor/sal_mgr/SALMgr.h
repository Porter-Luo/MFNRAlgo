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

#ifndef HW_SENSOR_SAL_MGR_SALMGR_H_
#define HW_SENSOR_SAL_MGR_SALMGR_H_

#include <mtkcam-interfaces/hw/sensor/IHalSensor.h>

#include <time.h>

#include <map>
#include <memory>
#include <string>
#include <thread>
#include <vector>
#include <unordered_map>

#include "MtkCameraV4L2API.h"
#include "./SAL_MtkMediaCtrlDef.h"
#include "./mtk_cam-fw-stats.h"
#include "./SAL_nodeConfig.h"

/* To test SAL shading function */
#define MGR_SAL_SHADING 1
/* enable seninf debug mode, dump IRQ & DEBUG_2 info,
   disable in normal test, otherwise it will cause SALMgr fail! */
#define SENINF_DEBUG_MODE 0

#ifndef TRUE
#define TRUE 1
#endif

#ifndef FALSE
#define FALSE 0
#endif

#define STREAM_NUM 5
#define COMPLETE_ENTITY_ID 6

enum {
  PIPE1 = 0,
  PIPE2,
  PIPE3,
  PIPE4,
  PIPE5,
  PIPE_SENSOR,
};
/*
typedef enum {
  MAIN_CAM = 0,
  SUB_CAM,
  SUPPORT_SENSOR_AMOUNT,
  NO_SENSOR = 999,
} SensorId;
*/
typedef enum {
  MAIN_CAM = IMGSENSOR_SENSOR_IDX::IMGSENSOR_SENSOR_IDX_MAIN,
  SUB_CAM = IMGSENSOR_SENSOR_IDX::IMGSENSOR_SENSOR_IDX_SUB,
  MAIN2_CAM = IMGSENSOR_SENSOR_IDX::IMGSENSOR_SENSOR_IDX_MAIN2,
  SUB2_CAM = IMGSENSOR_SENSOR_IDX::IMGSENSOR_SENSOR_IDX_SUB2,
  MAIN3_CAM = IMGSENSOR_SENSOR_IDX::IMGSENSOR_SENSOR_IDX_MAIN3,
  SUPPORT_SENSOR_AMOUNT,
  NO_SENSOR = 999,
} SensorId;

typedef enum {
  RAW,
  MRAW,
  CAMSV,
  CAMSVx2,
} EngineType;

typedef enum {
  NO_RAW = 0,
  SINGLE_RAW,
  DUAL_RAW,
} RawUsage;

typedef enum {
  NO_CAMSV = 0,
  SINGLE_CAMSV,
  DUAL_CAMSV,
} SvUsage;

typedef enum {
  BIN_AUTO = 0,
  BIN_OFF = BIN_AUTO,
  BIN_ON,
} BinSwitch;

typedef enum {
  FRZ_RATIO_AUTO = 0,
  FRZ_RATIO_MIN = 70,
  FRZ_RATIO_MAX = 95,
  FRZ_OFF = 100,  // FRZ is off
} FrzRatioLimit;

typedef enum {
  STRAT_DEFAULT = 3,  // Power -> Quality -> Resource
} ResourceStrategy;

typedef enum {
  IMMEDIATEMODE = -1,
  NORMALMODE = 0,
} ControlMode;

/**
 * AE algo-aligned multi-exposure order definition
 *
 * Order starts from longer to shorter exposure.
 */
typedef enum {
  L_EXPOSURE,
  M_EXPOSURE,  // Normal or Medium
  S_EXPOSURE,
  SS_EXPOSURE,
  SSS_EXPOSURE,
  MAX_EXPOSURE_NUM,
} ExposureList;

/**
 * RAW engine feature ID
 *
 * Map to V4L2_CID_MTK_FEATURE in kernel driver
 * FIXME(MTK): shrink by fixed sensor exposure order
 * TODO(MTK): move to kernel driver userspace header
 */
enum EFeatureId : int {
  NORMAL_FEATURE                  = (0  << 0),
  STAGGER_2_EXPOSURE_LE_SE        = (1  << 0),
  STAGGER_2_EXPOSURE_SE_LE        = (2  << 0),
  STAGGER_3_EXPOSURE_LE_ME_SE     = (3  << 0),
  STAGGER_3_EXPOSURE_SE_ME_LE     = (4  << 0),
  MSTREAM_NE_SE                   = (5  << 0),
  MSTREAM_SE_NE                   = (6  << 0),
  VHDR_MASK                       = (15 << 0),
  HIGHFPS_2_SUBSAMPLE             = (1  << 4),
  HIGHFPS_4_SUBSAMPLE             = (2  << 4),
  HIGHFPS_8_SUBSAMPLE             = (3  << 4),
  HIGHFPS_16_SUBSAMPLE            = (4  << 4),
  HIGHFPS_32_SUBSAMPLE            = (5  << 4),
  OFFLINE_M2M                     = (1  << 8),
  PURE_OFFLINE_M2M                = (1  << 9),
  TIMESHARE_GROUP_ID_1            = (1  << 12),
  HDR_MEMORY_SAVING               = (1  << 13),
  EXT_ISP_CUS_1                   = (1  << 14),
  WITH_W_CHANNEL                  = (1  << 16),
};


/* Dip driver Mode select: */
/* MTK_ISP_CTX_MODE_DEBUG_OFF: enable hardware */
/* MTK_ISP_CTX_MODE_DEBUG_BYPASS_JOB_TRIGGER: keep all v4l2 common framework */
/*     flow except trigger hardware operaion */
/* MTK_ISP_CTX_MODE_DEBUG_BYPASS_ALL: By pass all platform-dependent */
/*     v4l2 kernel flow, mark buffer status done right after enqueue IOCTL */
/*     received */
#define MTK_ISP_CTX_MODE_DEBUG_OFF (0)  // Full normal flow
#define MTK_ISP_CTX_MODE_DEBUG_BYPASS_JOB_TRIGGER \
  (1)  // Full normal flow except calling SAL start op
#define MTK_ISP_CTX_MODE_DEBUG_BYPASS_ALL \
  (2)  // Fake enque/deque, mark buffer status done immediately

#if 0
#define V4L2_CID_PRIVATE_UT_NUM (V4L2_CID_USER_BASE | 0x1001)
#define V4L2_CID_PRIVATE_SET_CTX_MODE_NUM (V4L2_CID_PRIVATE_UT_NUM + 1)

#define V4L2_CID_PRIVATE_SAL_NUM (V4L2_CID_USER_BASE + 0x1100)
#define V4L2_CID_PRIVATE_GET_BIN_INFO (V4L2_CID_PRIVATE_SAL_NUM + 1)
#define V4L2_CID_PRIVATE_GET_PURE_RAW_INFO (V4L2_CID_PRIVATE_SAL_NUM + 2)
#define V4L2_CID_PRIVATE_GET_PROCESS_RAW_INFO (V4L2_CID_PRIVATE_SAL_NUM + 3)
#define V4L2_CID_PRIVATE_RAW_PATH (V4L2_CID_PRIVATE_SAL_NUM + 4)

#define V4L2_CID_MTK_CAM_USED_ENGINE_LIMIT (V4L2_CID_USER_MTK_CAM_BASE + 1)
#define V4L2_CID_MTK_CAM_BIN_LIMIT (V4L2_CID_USER_MTK_CAM_BASE + 2)
#define V4L2_CID_MTK_CAM_FRZ_LIMIT (V4L2_CID_USER_MTK_CAM_BASE + 3)
#define V4L2_CID_MTK_CAM_RESOURCE_PLAN_POLICY (V4L2_CID_USER_MTK_CAM_BASE + 4)
#define V4L2_CID_MTK_CAM_USED_ENGINE (V4L2_CID_USER_MTK_CAM_BASE + 5)
#define V4L2_CID_MTK_CAM_BIN (V4L2_CID_USER_MTK_CAM_BASE + 6)
#define V4L2_CID_MTK_CAM_FRZ (V4L2_CID_USER_MTK_CAM_BASE + 7)
#define V4L2_CID_MTK_CAM_USED_ENGINE_TRY (V4L2_CID_USER_MTK_CAM_BASE + 8)
#define V4L2_CID_MTK_CAM_BIN_TRY (V4L2_CID_USER_MTK_CAM_BASE + 9)
#define V4L2_CID_MTK_CAM_FRZ_TRY (V4L2_CID_USER_MTK_CAM_BASE + 10)
#define V4L2_CID_MTK_CAM_PIXEL_RATE (V4L2_CID_USER_MTK_CAM_BASE + 11)
#define V4L2_CID_MTK_CAM_FEATURE (V4L2_CID_USER_MTK_CAM_BASE + 12)
#endif

#define V4L2_EVENT_REQUEST_DRAINED (V4L2_EVENT_PRIVATE_START + 1)

#if 0
#define V4L2_CID_MTK_IMGSENSOR_BASE (V4L2_CID_USER_BASE | 0xf000)
#define V4L2_CID_MTK_SHUTTER_GAIN_SYNC (V4L2_CID_MTK_IMGSENSOR_BASE + 4)
#define V4L2_CID_MTK_STAGGER_AE_CTRL (V4L2_CID_MTK_IMGSENSOR_BASE + 15)

struct mtk_hdr_exposure {
  __u32 llle_exposure;
  __u32 lle_exposure;
  __u32 le_exposure;
  __u32 me_exposure;
  __u32 se_exposure;
  __u32 sse_exposure;
  __u32 ssse_exposure;
};

struct mtk_hdr_gain {
  __u32 llle_gain;
  __u32 lle_gain;
  __u32 le_gain;
  __u32 me_gain;
  __u32 se_gain;
  __u32 sse_gain;
  __u32 ssse_gain;
};

struct mtk_highfps_ae {
  __u32 shutter;
  __u32 gain;
};


struct mtk_hdr_ae {
  struct mtk_hdr_exposure exposure;
  struct mtk_hdr_gain gain;
};
#endif

struct SALWinSize {
  int w, h;
};

typedef enum {
  TEST_PATTERN,
  NORMAL,
} SensorMode;

typedef struct {
  unsigned int id;
  uint64_t value;
  int request_fd;
} SensorControl;

struct sal_requestFD {
  int FD;
  bool in_use;
};

struct sal_requestFD_pool {
  vector<sal_requestFD> requestFDs;
  int requestFD_index;
  pthread_mutex_t request_lock;
};

typedef enum {
  CHANNEL_ID_UNKNOWN = 0,
  CHANNEL_ID_IMG0,
  CHANNEL_ID_IMG1,
  CHANNEL_ID_IMG2,
  CHANNEL_ID_PDAF_START,
  CHANNEL_ID_PDAF0 = CHANNEL_ID_PDAF_START,
  CHANNEL_ID_PDAF1,
  CHANNEL_ID_PDAF2,
  CHANNEL_ID_PDAF3,
  CHANNEL_ID_PDAF4,
  CHANNEL_ID_PDAF5,
  CHANNEL_ID_PDAF_END,
  CHANNEL_ID_MAX = CHANNEL_ID_PDAF_END,
} ChannelId;

struct SensorInfo {
  unsigned int id = NO_SENSOR;
  NSCam::MSize size;
  NSCam::MSize metaSize[CHANNEL_ID_MAX];
  SensorMode sensorMode;
  unsigned int sensorScenario =
    SENSOR_SCENARIO_ID_ENUM::SENSOR_SCENARIO_ID_NONE;
  struct v4l2_fract interval;
  __u32 hblank;
  __u32 vblank;
  __u64 pixel_rate;
  __u64 cust_pixel_rate;
  uint32_t fps;
};

struct ExposureTable {
  int shutter;
  int gain;
};

class PipeDepolymemt {
 public:
  explicit PipeDepolymemt(int pipe) {
    mPipeId = pipe;
    rawUsage = SINGLE_RAW;
    svUsage = SINGLE_CAMSV;
    binSwitch = BIN_AUTO;
    frzRatio = 100;
    m_node_infos.clear();
  }

  int mPipeId;
  RawUsage rawUsage;
  SvUsage svUsage;
  BinSwitch binSwitch;
  int frzRatio;
  std::vector<SALVideoNodeInfo> m_node_infos;
  SensorInfo sensorInfo;
};

class MGR_SAL {
  friend class PipeDepolymemt;

 public:
  MGR_SAL() = default;
  explicit MGR_SAL(struct sal_info salinfo);

  int Int(void);
  int Deint(void);
  int Lunch_ccd(void);
  int CloseMediadev(void);
  int ResetMediadev(void);
  int StreamOff(PipeDepolymemt* pipe);
  int StreamOn(PipeDepolymemt* pipe);
  int QueStaggerSensorCtrl(PipeDepolymemt* pipe,
                           int control_id,
                           int exp_me,
                           int gain_me);
  int QueSensorCtrl(PipeDepolymemt* pipe,
                           int control_id,
                           struct ExposureTable exp_table[],
                           int enque_mode);
  int QueShutterGain(PipeDepolymemt* pipe,
                           int control_id,
                           int exp_me,
                           int gain_me);
  int QueBuf(PipeDepolymemt* pipe);
  int AllocateRequestFDs(void);
  int QueueRequestFD(void);
  int ReInitRequestFD(int request_fd_index);
  bool IsRequestFDAvailable(void);
  int IncreaseRequestFDIndex(void);
  int CloseRequestFDs(void);
  int RequestFD(int request_fd_index);
  int CurrentBufferIndex(void);
  int DeqBuf(PipeDepolymemt* pipe);
  int ProcEgnSubscribeEvent(PipeDepolymemt* pipe);
  int ProcEgnDequeueEvent(PipeDepolymemt* pipe);
  int QueryCap(struct SALVideoNodeInfo& info);
  int QueryFormats(struct SALVideoNodeInfo& info);
  int SetSubdevPadFormat(PipeDepolymemt* pipe, struct SALVideoNodeInfo& info);
  int SetFormat(struct SALVideoNodeInfo& info);
  int SetupBuffers(struct SALVideoNodeInfo& info);
  int SetSensorControl(int control_id,
                       int control_value,
                       std::shared_ptr<MediaEntity> entity);
  int SetSenifControl(int control_id,
                      int control_value,
                      std::shared_ptr<MediaEntity> entity);
  int ConfigRes(PipeDepolymemt* pipe);
  int ConfigSensor(PipeDepolymemt* pipe);
  int ConfigPipe(PipeDepolymemt* pipe,
                  std::vector<struct SALVideoNodeInfo> streamInfos);
  int GetMediaEntities(void);
  int SetupLinks(bool store_only);
  int EnableLink(const char* src_name, const char* sink_name);
  int DisableLink(const char* src_name, const char* sink_name);
  int InitIon(void);
  void UnInitIon(void);
  int AllocateStreamBuffers(PipeDepolymemt* pipe);
  int FreeStreamBuffers(PipeDepolymemt* pipe);
  void SetTimerTimeout(int delay);
  void TimerStop();
  int SubVideoNodeGetControl(std::shared_ptr<MediaEntity> Entity,
                             int control_id,
                             int* control_value);
  int SubVideoNodeSetControl(std::shared_ptr<MediaEntity> Entity,
                             int control_id,
                             int control_value,
                             int request_fd);
  int SubVideoNodeSetHDRControl(std::shared_ptr<MediaEntity> Entity,
                                int control_id,
                                int me_shutter,
                                int me_gain,
                                int request_fd);
  int SubVideoNodeSetHighFPSControl(std::shared_ptr<MediaEntity> Entity,
                                int control_id,
                                int me_shutter,
                                int me_gain,
                                int request_fd);
  int setExposure(std::shared_ptr<MediaEntity> Entity,
                                       int control_id,
                                       struct ExposureTable exp_table[],
                                       int request_fd);
  void ConfigStreamBuffer(PipeDepolymemt* pipe);
  void SetupStreamBuffer(PipeDepolymemt* pipe);
  void MetaInConfig(struct SALVideoNodeInfo& nodeInfo);
  auto readInputMeta(mtk_cam_uapi_meta_raw_stats_cfg* meta_config);
  void loadMetaConfig(mtk_cam_uapi_meta_raw_stats_cfg* meta_config);
  int VideoNodeSubscribeevent(std::shared_ptr<MediaEntity> Entity, int event);
  int VideoNodeUnsubscribeevent(std::shared_ptr<MediaEntity> Entity, int event);
  int VideoNodeDeqevent(std::shared_ptr<MediaEntity> Entity);
  int VideoNodeDeqeventReqDrained(std::shared_ptr<MediaEntity> Entity);
  SALWinSize testmdlSize(void);
  int UpdateRequestFDs(int request_fd_index);
  void* GetBufVa(PipeDepolymemt* pipe, int buffer_index,
                int video_node_id);

 private:
  enum v4l2_buf_type VideoNodeGetBufType(std::shared_ptr<MediaEntity> Entity);
  int SubVideoNodeQueryFormats(
      unsigned int pad,
      std::shared_ptr<MediaEntity> Entity,
      map<unsigned int, std::vector<SizeRange>> formats);
  int SubVideoNodeEnumSetFrameIntervals(std::shared_ptr<MediaEntity> Entity,
                                        struct v4l2_subdev_format& Format);
  int SubVideoNodeSetFormat(std::shared_ptr<MediaEntity> Entity,
                            struct v4l2_subdev_format& Format);
  int SubVideoNodeGetFormat(std::shared_ptr<MediaEntity> Entity,
                            struct v4l2_subdev_format& Format);
  int SetSubdevFormat(std::shared_ptr<MediaEntity> entitysenIf,
                      struct v4l2_subdev_format& Format);
  int VideoNodeQueryCap(std::shared_ptr<MediaEntity> Entity);
  int VideoNodeQueryFormats(std::shared_ptr<MediaEntity> Entity);
  int VideoNodeSetFormat(std::shared_ptr<MediaEntity> Entity,
                         V4L2Format& v4l2_fmt);
  int VideoNodeBufRelease(std::shared_ptr<MediaEntity> Entity,
                          enum v4l2_memory memory_type);
  int VideoNodeStart(std::shared_ptr<MediaEntity> Entity);
  int VideoNodePutFrame(std::shared_ptr<MediaEntity> Entity,
                        V4L2Buffer& buffer);
  int VideoNodeGrabFrame(std::shared_ptr<MediaEntity> Entity,
                         V4L2Format& v4l2_fmt,
                         vector<void*> mapped);
  int VideoNodeUnmapMem(std::shared_ptr<MediaEntity> Entity,
                        vector<void*> addr);
  int VideoNodeStop(std::shared_ptr<MediaEntity> Entity);
  int VideoNodeEnumFramesizes(std::shared_ptr<MediaEntity> Entity);
  int allocVirtBuf(AMEM_BUF_INFO* pInfo);
  int freeVirtBuf(AMEM_BUF_INFO* pInfo);
  int mapPhyAddr(AMEM_BUF_INFO* pInfo);
  int unmapPhyAddr(AMEM_BUF_INFO* pInfo);
  int destroyMemBuf(unsigned int bufCnt, AMEM_BUF_INFO *bufInfo);
  int createMemBuf(unsigned int &memSize,
          unsigned int bufCnt, AMEM_BUF_INFO *bufInfo);
  int queryPadFormats(unsigned int pad,
                                  std::shared_ptr<MediaEntity> Entity,
                                  std::vector<unsigned int>& formats);
  std::vector<unsigned int> querySensorFormat(PipeDepolymemt* pipe);
  int getSensorMbusCode(unsigned int sensorScenario,
                        PipeDepolymemt* pipe);
  int TryReInitRequestFD(void);
  int SubdevSetControl(std::shared_ptr<MediaEntity> subDevEntity,
                        struct v4l2_ext_control* ext_control,
                        int requestFd);
  struct mtk_sensor_static_param getSensorStaticInformation(
      std::shared_ptr<MediaEntity> Entity,
      uint32_t sensorScenario,
      int32_t& status) const;
  int32_t setFrameInterval(std::shared_ptr<MediaEntity> Entity,
                                    struct v4l2_subdev_format& Format,
                                    uint32_t fps,
                                    bool active);
  int32_t getFrameIntervals(
      std::shared_ptr<MediaEntity> Entity,
      struct v4l2_subdev_frame_interval& frameInterval);

 public:
  MtkCameraV4L2API* mtkV4l2Cam_ = NULL;

  int m_enflags = 0;
  vector<std::shared_ptr<MediaEntity>> m_mediaEntity;

  unsigned int m_num_buffers = 0;
  unsigned int m_capture_num = 0;
  SensorMode mSensorMode = NORMAL;
  unsigned int hasdumpbuf = 0;
  int mdev_index = 0;
  int planeinx = 0;
  bool timer_clear = 0;
  bool timer_timeout = 0;
  bool test_is_running = 0;
  unsigned int enqueued_request_num = 0;
  int staggerExposureNums = 0;
  int subsample_ratio = 0;
  struct sal_requestFD_pool* p_requestfd_pool = NULL;
  std::string dump_prefix = "/data/";

 private:
  struct sal_requestFD_pool requestfd_pool;
  struct sal_requestFD_pool used_requestfd_pool;

  const std::string mdev_name = "mtk-cam";
  const std::string hub_name = "mtk-cam raw-0";
  const std::string rawi2_source_name = "mtk-cam raw-0 rawi-2";
  const std::string tuning_source_name = "mtk-cam raw-0 meta-input";
  const std::string tuning_sink1_name = "mtk-cam raw-0 partial-meta-0";
  const std::string tuning_sink2_name = "mtk-cam raw-0 partial-meta-1";
  const std::string tuning_sink3_name = "mtk-cam raw-0 partial-meta-2";
  const std::string ext_sink1_name = "mtk-cam raw-0 ext-meta-0";
  const std::string ext_sink2_name = "mtk-cam raw-0 ext-meta-1";
  const std::string ext_sink3_name = "mtk-cam raw-0 ext-meta-2";
  const std::string imgo_sink_name = "mtk-cam raw-0 main-stream";
  const std::string yuvo1_sink_name = "mtk-cam raw-0 yuvo-1";
  const std::string yuvo2_sink_name = "mtk-cam raw-0 yuvo-2";
  const std::string yuvo3_sink_name = "mtk-cam raw-0 yuvo-3";
  const std::string yuvo4_sink_name = "mtk-cam raw-0 yuvo-4";
  const std::string yuvo5_sink_name = "mtk-cam raw-0 yuvo-5";
  const std::string rzh1n2to1_sink_name = "mtk-cam raw-0 rzh1n2to-1";
  const std::string rzh1n2to2_sink_name = "mtk-cam raw-0 rzh1n2to-2";
  const std::string rzh1n2to3_sink_name = "mtk-cam raw-0 rzh1n2to-3";
  const std::string drzb2no1_sink_name = "mtk-cam raw-0 drzb2no-1";
  const std::string ipuo_sink_name = "mtk-cam raw-0 ipuo";
  const std::string drzs4no1_sink_name = "mtk-cam raw-0 drzs4no-1";
  const std::string drzs4no2_sink_name = "mtk-cam raw-0 drzs4no-2";
  const std::string drzs4no3_sink_name = "mtk-cam raw-0 drzs4no-3";
  const std::string sv_imgo_1_sink_name = "mtk-cam raw-0 sv-imgo-1";
  const std::string sv_imgo_2_sink_name = "mtk-cam raw-0 sv-imgo-2";
  const std::string svhub_name = "mtk-cam camsv-0";
  const std::string svhub_sink_name = "mtk-cam camsv-0 main-stream";
  const std::string mrawhub_name = "mtk-cam mraw-0";
  const std::string mraw_tuning_source_name = "mtk-cam mraw-0 meta-input";
  const std::string mraw_tuning_sink1_name = "mtk-cam mraw-0 partial-meta-0";
  const std::string seninf_name = "seninf-0";
  const std::string sensor_name = "sensor0";

  const std::string sec_hub_name = "mtk-cam raw-1";
  const std::string sec_rawi2_source_name = "mtk-cam raw-1 rawi-2";
  const std::string sec_tuning_source_name = "mtk-cam raw-1 meta-input";
  const std::string sec_tuning_sink1_name = "mtk-cam raw-1 partial-meta-0";
  const std::string sec_tuning_sink2_name = "mtk-cam raw-1 partial-meta-1";
  const std::string sec_tuning_sink3_name = "mtk-cam raw-1 partial-meta-2";
  const std::string sec_ext_sink1_name = "mtk-cam raw-1 ext-meta-0";
  const std::string sec_ext_sink2_name = "mtk-cam raw-1 ext-meta-1";
  const std::string sec_ext_sink3_name = "mtk-cam raw-1 ext-meta-2";
  const std::string sec_imgo_sink_name = "mtk-cam raw-1 main-stream";
  const std::string sec_yuvo1_sink_name = "mtk-cam raw-1 yuvo-1";
  const std::string sec_yuvo2_sink_name = "mtk-cam raw-1 yuvo-2";
  const std::string sec_yuvo3_sink_name = "mtk-cam raw-1 yuvo-3";
  const std::string sec_yuvo4_sink_name = "mtk-cam raw-1 yuvo-4";
  const std::string sec_yuvo5_sink_name = "mtk-cam raw-1 yuvo-5";
  const std::string sec_rzh1n2to1_sink_name = "mtk-cam raw-1 rzh1n2to-1";
  const std::string sec_rzh1n2to2_sink_name = "mtk-cam raw-1 rzh1n2to-2";
  const std::string sec_rzh1n2to3_sink_name = "mtk-cam raw-1 rzh1n2to-3";
  const std::string sec_drzb2no1_sink_name = "mtk-cam raw-1 drzb2no-1";
  const std::string sec_ipuo_sink_name = "mtk-cam raw-1 ipuo";
  const std::string sec_drzs4no1_sink_name = "mtk-cam raw-1 drzs4no-1";
  const std::string sec_drzs4no2_sink_name = "mtk-cam raw-1 drzs4no-2";
  const std::string sec_drzs4no3_sink_name = "mtk-cam raw-1 drzs4no-3";
  const std::string sec_sv_imgo_1_sink_name = "mtk-cam raw-1 sv-imgo-1";
  const std::string sec_sv_imgo_2_sink_name = "mtk-cam raw-1 sv-imgo-2";
  const std::string sec_svhub_name = "mtk-cam camsv-1";
  const std::string sec_svhub_sink_name = "mtk-cam camsv-1 main-stream";
  const std::string sec_mrawhub_name = "mtk-cam mraw-1";
  const std::string sec_mraw_tuning_source_name = "mtk-cam mraw-1 meta-input";
  const std::string sec_mraw_tuning_sink1_name =
                                              "mtk-cam mraw-1 partial-meta-0";
  const std::string sec_seninf_name = "seninf-1";
  const std::string sec_sensor_name = "sensor1";

  const std::string thd_hub_name = "mtk-cam raw-2";
  const std::string thd_rawi2_source_name = "mtk-cam raw-2 rawi-2";
  const std::string thd_tuning_source_name = "mtk-cam raw-2 meta-input";
  const std::string thd_tuning_sink1_name = "mtk-cam raw-2 partial-meta-0";
  const std::string thd_tuning_sink2_name = "mtk-cam raw-2 partial-meta-1";
  const std::string thd_tuning_sink3_name = "mtk-cam raw-2 partial-meta-2";
  const std::string thd_ext_sink1_name = "mtk-cam raw-2 ext-meta-0";
  const std::string thd_ext_sink2_name = "mtk-cam raw-2 ext-meta-1";
  const std::string thd_ext_sink3_name = "mtk-cam raw-2 ext-meta-2";
  const std::string thd_imgo_sink_name = "mtk-cam raw-2 main-stream";
  const std::string thd_yuvo1_sink_name = "mtk-cam raw-2 yuvo-1";
  const std::string thd_yuvo2_sink_name = "mtk-cam raw-2 yuvo-2";
  const std::string thd_yuvo3_sink_name = "mtk-cam raw-2 yuvo-3";
  const std::string thd_yuvo4_sink_name = "mtk-cam raw-2 yuvo-4";
  const std::string thd_yuvo5_sink_name = "mtk-cam raw-2 yuvo-5";
  const std::string thd_rzh1n2to1_sink_name = "mtk-cam raw-2 rzh1n2to-1";
  const std::string thd_rzh1n2to2_sink_name = "mtk-cam raw-2 rzh1n2to-2";
  const std::string thd_rzh1n2to3_sink_name = "mtk-cam raw-2 rzh1n2to-3";
  const std::string thd_drzb2no1_sink_name = "mtk-cam raw-2 drzb2no-1";
  const std::string thd_ipuo_sink_name = "mtk-cam raw-2 ipuo";
  const std::string thd_drzs4no1_sink_name = "mtk-cam raw-2 drzs4no-1";
  const std::string thd_drzs4no2_sink_name = "mtk-cam raw-2 drzs4no-2";
  const std::string thd_drzs4no3_sink_name = "mtk-cam raw-2 drzs4no-3";
  const std::string thd_sv_imgo_1_sink_name = "mtk-cam raw-2 sv-imgo-1";
  const std::string thd_sv_imgo_2_sink_name = "mtk-cam raw-2 sv-imgo-2";
  const std::string thd_svhub_name = "mtk-cam camsv-2";
  const std::string thd_svhub_sink_name = "mtk-cam camsv-2 main-stream";
  const std::string thd_mrawhub_name = "mtk-cam mraw-2";
  const std::string thd_mraw_tuning_source_name = "mtk-cam mraw-2 meta-input";
  const std::string thd_mraw_tuning_sink1_name =
                                              "mtk-cam mraw-2 partial-meta-0";
  const std::string thd_seninf_name = "seninf-2";
  const std::string thd_sensor_name = "sensor2";

  const std::string fourth_svhub_name = "mtk-cam camsv-3";
  const std::string fourth_svhub_sink_name = "mtk-cam camsv-3 main-stream";
  const std::string fourth_mrawhub_name = "mtk-cam mraw-3";
  const std::string fourth_mraw_tuning_source_name
                                                = "mtk-cam mraw-3 meta-input";
  const std::string fourth_mraw_tuning_sink1_name
                                            = "mtk-cam mraw-3 partial-meta-0";

  const std::string fourth_seninf_name = "seninf-3";
  const std::string fourth_sensor_name = "sensor3";

  const std::string fifth_svhub_name = "mtk-cam camsv-4";
  const std::string fifth_svhub_sink_name = "mtk-cam camsv-4 main-stream";
  const std::string fifth_sensor_name = "sensor4";
  const std::string fifth_seninf_name = "seninf-4";

  /*
  const MediaCtrl_P1Topology completeTopology_ = {
      MEDIA_CONTROLLER_P1_Unused,
      mdev_name,
      hub_name,
      rawi2_source_name,
      tuning_source_name,
      tuning_sink1_name,
      tuning_sink2_name,
      tuning_sink3_name,
      ext_sink1_name,
      ext_sink2_name,
      ext_sink3_name,
      imgo_sink_name,
      yuvo1_sink_name,
      yuvo2_sink_name,
      yuvo3_sink_name,
      yuvo4_sink_name,
      yuvo5_sink_name,
      drzs4no1_sink_name,
      drzs4no2_sink_name,
      drzs4no3_sink_name,
      rzh1n2to1_sink_name,
      rzh1n2to2_sink_name,
      rzh1n2to3_sink_name,
      sv_imgo_1_sink_name,
      sv_imgo_2_sink_name,
      svhub_name,
      svhub_sink_name,
      mrawhub_name,
      mraw_tuning_source_name,
      mraw_tuning_sink1_name,
      fourth_seninf_name,
      //seninf_name,
      sensor_name,
      sec_hub_name,
      sec_rawi2_source_name,
      sec_tuning_source_name,
      sec_tuning_sink1_name,
      sec_tuning_sink2_name,
      sec_tuning_sink3_name,
      sec_ext_sink1_name,
      sec_ext_sink2_name,
      sec_ext_sink3_name,
      sec_imgo_sink_name,
      sec_yuvo1_sink_name,
      sec_yuvo2_sink_name,
      sec_yuvo3_sink_name,
      sec_yuvo4_sink_name,
      sec_yuvo5_sink_name,
      sec_drzs4no1_sink_name,
      sec_drzs4no2_sink_name,
      sec_drzs4no3_sink_name,
      sec_rzh1n2to1_sink_name,
      sec_rzh1n2to2_sink_name,
      sec_rzh1n2to3_sink_name,
      sec_sv_imgo_1_sink_name,
      sec_sv_imgo_2_sink_name,
      sec_svhub_name,
      sec_svhub_sink_name,
      sec_mrawhub_name,
      sec_mraw_tuning_source_name,
      sec_mraw_tuning_sink1_name,
      //fourth_seninf_name,
      seninf_name,
      sec_sensor_name,
  };
  */

  const MediaCtrl_P1Topology completeTopology_ = {
      MEDIA_CONTROLLER_P1_Unused,
      mdev_name,
      hub_name,
      rawi2_source_name,
      tuning_source_name,
      tuning_sink1_name,
      tuning_sink2_name,
      tuning_sink3_name,
      ext_sink1_name,
      ext_sink2_name,
      ext_sink3_name,
      imgo_sink_name,
      yuvo1_sink_name,
      yuvo2_sink_name,
      yuvo3_sink_name,
      yuvo4_sink_name,
      yuvo5_sink_name,
      drzs4no1_sink_name,
      drzs4no2_sink_name,
      drzs4no3_sink_name,
      rzh1n2to1_sink_name,
      rzh1n2to2_sink_name,
      rzh1n2to3_sink_name,
      drzb2no1_sink_name,
      ipuo_sink_name,
      sv_imgo_1_sink_name,
      sv_imgo_2_sink_name,
      svhub_name,
      svhub_sink_name,
      mrawhub_name,
      mraw_tuning_source_name,
      mraw_tuning_sink1_name,
      fourth_seninf_name,
      sensor_name,
      sec_hub_name,
      sec_rawi2_source_name,
      sec_tuning_source_name,
      sec_tuning_sink1_name,
      sec_tuning_sink2_name,
      sec_tuning_sink3_name,
      sec_ext_sink1_name,
      sec_ext_sink2_name,
      sec_ext_sink3_name,
      sec_imgo_sink_name,
      sec_yuvo1_sink_name,
      sec_yuvo2_sink_name,
      sec_yuvo3_sink_name,
      sec_yuvo4_sink_name,
      sec_yuvo5_sink_name,
      sec_drzs4no1_sink_name,
      sec_drzs4no2_sink_name,
      sec_drzs4no3_sink_name,
      sec_rzh1n2to1_sink_name,
      sec_rzh1n2to2_sink_name,
      sec_rzh1n2to3_sink_name,
      sec_drzb2no1_sink_name,
      sec_ipuo_sink_name,
      sec_sv_imgo_1_sink_name,
      sec_sv_imgo_2_sink_name,
      sec_svhub_name,
      sec_svhub_sink_name,
      sec_mrawhub_name,
      sec_mraw_tuning_source_name,
      sec_mraw_tuning_sink1_name,
      seninf_name,
      sec_sensor_name,
      thd_hub_name,
      thd_rawi2_source_name,
      thd_tuning_source_name,
      thd_tuning_sink1_name,
      thd_tuning_sink2_name,
      thd_tuning_sink3_name,
      thd_ext_sink1_name,
      thd_ext_sink2_name,
      thd_ext_sink3_name,
      thd_imgo_sink_name,
      thd_yuvo1_sink_name,
      thd_yuvo2_sink_name,
      thd_yuvo3_sink_name,
      thd_yuvo4_sink_name,
      thd_yuvo5_sink_name,
      thd_drzs4no1_sink_name,
      thd_drzs4no2_sink_name,
      thd_drzs4no3_sink_name,
      thd_rzh1n2to1_sink_name,
      thd_rzh1n2to2_sink_name,
      thd_rzh1n2to3_sink_name,
      thd_drzb2no1_sink_name,
      thd_ipuo_sink_name,
      thd_sv_imgo_1_sink_name,
      thd_sv_imgo_2_sink_name,
      thd_svhub_name,
      thd_svhub_sink_name,
      thd_mrawhub_name,
      thd_mraw_tuning_source_name,
      thd_mraw_tuning_sink1_name,
      thd_seninf_name,
      thd_sensor_name,
      fourth_svhub_name,
      fourth_svhub_sink_name,
      fourth_mrawhub_name,
      fourth_mraw_tuning_source_name,
      fourth_mraw_tuning_sink1_name,
      fifth_seninf_name,
      fourth_sensor_name,
      fifth_svhub_name,
      fifth_svhub_sink_name,
      sec_seninf_name,
      fifth_sensor_name,
  };

  const MediaCtrl_P1Topology singleMainTopology_ = {
      MEDIA_CONTROLLER_P1_Unused,
      mdev_name,
      hub_name,
      rawi2_source_name,
      tuning_source_name,
      tuning_sink1_name,
      tuning_sink2_name,
      tuning_sink3_name,
      ext_sink1_name,
      ext_sink2_name,
      ext_sink3_name,
      imgo_sink_name,
      yuvo1_sink_name,
      yuvo2_sink_name,
      yuvo3_sink_name,
      yuvo4_sink_name,
      yuvo5_sink_name,
      drzs4no1_sink_name,
      drzs4no2_sink_name,
      drzs4no3_sink_name,
      rzh1n2to1_sink_name,
      rzh1n2to2_sink_name,
      rzh1n2to3_sink_name,
      drzb2no1_sink_name,
      ipuo_sink_name,
      sv_imgo_1_sink_name,
      sv_imgo_2_sink_name,
      svhub_name,
      svhub_sink_name,
      mrawhub_name,
      mraw_tuning_source_name,
      mraw_tuning_sink1_name,
      fourth_seninf_name,
      sensor_name,
  };

  const MediaCtrl_P1Topology singleSubTopology_ = {
      MEDIA_CONTROLLER_P1_Unused,
      mdev_name,
      sec_hub_name,
      sec_rawi2_source_name,
      sec_tuning_source_name,
      sec_tuning_sink1_name,
      sec_tuning_sink2_name,
      sec_tuning_sink3_name,
      sec_ext_sink1_name,
      sec_ext_sink2_name,
      sec_ext_sink3_name,
      sec_imgo_sink_name,
      sec_yuvo1_sink_name,
      sec_yuvo2_sink_name,
      sec_yuvo3_sink_name,
      sec_yuvo4_sink_name,
      sec_yuvo5_sink_name,
      sec_drzs4no1_sink_name,
      sec_drzs4no2_sink_name,
      sec_drzs4no3_sink_name,
      sec_rzh1n2to1_sink_name,
      sec_rzh1n2to2_sink_name,
      sec_rzh1n2to3_sink_name,
      sec_drzb2no1_sink_name,
      sec_ipuo_sink_name,
      sec_sv_imgo_1_sink_name,
      sec_sv_imgo_2_sink_name,
      sec_svhub_name,
      sec_svhub_sink_name,
      sec_mrawhub_name,
      sec_mraw_tuning_source_name,
      sec_mraw_tuning_sink1_name,
      seninf_name,
      sec_sensor_name,
  };

  const MediaCtrl_P1Topology singleMain2Topology_ = {
      MEDIA_CONTROLLER_P1_Unused,
      mdev_name,
      thd_hub_name,
      thd_rawi2_source_name,
      thd_tuning_source_name,
      thd_tuning_sink1_name,
      thd_tuning_sink2_name,
      thd_tuning_sink3_name,
      thd_ext_sink1_name,
      thd_ext_sink2_name,
      thd_ext_sink3_name,
      thd_imgo_sink_name,
      thd_yuvo1_sink_name,
      thd_yuvo2_sink_name,
      thd_yuvo3_sink_name,
      thd_yuvo4_sink_name,
      thd_yuvo5_sink_name,
      thd_drzs4no1_sink_name,
      thd_drzs4no2_sink_name,
      thd_drzs4no3_sink_name,
      thd_rzh1n2to1_sink_name,
      thd_rzh1n2to2_sink_name,
      thd_rzh1n2to3_sink_name,
      thd_drzb2no1_sink_name,
      thd_ipuo_sink_name,
      thd_sv_imgo_1_sink_name,
      thd_sv_imgo_2_sink_name,
      thd_svhub_name,
      thd_svhub_sink_name,
      thd_mrawhub_name,
      thd_mraw_tuning_source_name,
      thd_mraw_tuning_sink1_name,
      thd_seninf_name,
      thd_sensor_name,
  };

  const MediaCtrl_P1Topology singleSub2Topology_ = {
      MEDIA_CONTROLLER_P1_Unused,
      mdev_name,
      hub_name,
      rawi2_source_name,
      tuning_source_name,
      tuning_sink1_name,
      tuning_sink2_name,
      tuning_sink3_name,
      ext_sink1_name,
      ext_sink2_name,
      ext_sink3_name,
      imgo_sink_name,
      yuvo1_sink_name,
      yuvo2_sink_name,
      yuvo3_sink_name,
      yuvo4_sink_name,
      yuvo5_sink_name,
      drzs4no1_sink_name,
      drzs4no2_sink_name,
      drzs4no3_sink_name,
      rzh1n2to1_sink_name,
      rzh1n2to2_sink_name,
      rzh1n2to3_sink_name,
      drzb2no1_sink_name,
      ipuo_sink_name,
      sv_imgo_1_sink_name,
      sv_imgo_2_sink_name,
      fourth_svhub_name,
      fourth_svhub_sink_name,
      mrawhub_name,
      mraw_tuning_source_name,
      mraw_tuning_sink1_name,
      fifth_seninf_name,
      fourth_sensor_name,
  };

  const MediaCtrl_P1Topology singleMain3Topology_ = {
      MEDIA_CONTROLLER_P1_Unused,
      mdev_name,
      hub_name,
      rawi2_source_name,
      tuning_source_name,
      tuning_sink1_name,
      tuning_sink2_name,
      tuning_sink3_name,
      ext_sink1_name,
      ext_sink2_name,
      ext_sink3_name,
      imgo_sink_name,
      yuvo1_sink_name,
      yuvo2_sink_name,
      yuvo3_sink_name,
      yuvo4_sink_name,
      yuvo5_sink_name,
      drzs4no1_sink_name,
      drzs4no2_sink_name,
      drzs4no3_sink_name,
      rzh1n2to1_sink_name,
      rzh1n2to2_sink_name,
      rzh1n2to3_sink_name,
      drzb2no1_sink_name,
      ipuo_sink_name,
      sv_imgo_1_sink_name,
      sv_imgo_2_sink_name,
      fifth_svhub_name,
      fifth_svhub_sink_name,
      mrawhub_name,
      mraw_tuning_source_name,
      mraw_tuning_sink1_name,
      sec_seninf_name,
      fifth_sensor_name,
  };

  const MediaCtrl_P1Topology entitySet_[STREAM_NUM + 1] = {
      singleMainTopology_,
      singleSubTopology_,
      singleMain2Topology_,
      singleSub2Topology_,
      singleMain3Topology_,
      completeTopology_,
  };

  struct EntityMap {
    std::shared_ptr<MediaEntity> entityStreamHub;
    std::shared_ptr<MediaEntity> entitySensor;
    std::shared_ptr<MediaEntity> entitySenIf;
    std::shared_ptr<MediaEntity> entityMetain;
    std::shared_ptr<MediaEntity> entityMainStream;
    std::shared_ptr<MediaEntity> entityMetaout0;
    std::shared_ptr<MediaEntity> entityMetaout1;
    std::shared_ptr<MediaEntity> entityMetaout2;
    std::shared_ptr<MediaEntity> entityYuv1Stream;
    std::shared_ptr<MediaEntity> entityYuv2Stream;
    std::shared_ptr<MediaEntity> entityYuv3Stream;
    std::shared_ptr<MediaEntity> entityYuv4Stream;
    std::shared_ptr<MediaEntity> entityYuv5Stream;
    std::shared_ptr<MediaEntity> entityCrz1Stream;
    std::shared_ptr<MediaEntity> entitySvMainStream;
    std::shared_ptr<MediaEntity> entitySvStreamHub;
  };

  EntityMap entityMapper_[STREAM_NUM];
};

struct sal_info {
  unsigned int num_buffers;
  unsigned int loopcount_num;
  unsigned int dumpbuf;
};

int mIonDrv;
bool mIsIonAvailable;
BufferAllocator* mBufAllocator;
void *buffer_va = NULL;
std::unordered_map<SensorId, vector<unsigned int>> sensorModeStorage_;
void *ccd_handle;
bool mIsCCDLaunched = false;

#endif  // HW_SENSOR_SAL_MGR_SALMGR_H_
