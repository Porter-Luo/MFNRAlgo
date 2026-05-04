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

#ifndef HW_SENSOR_SAL_MGR_MC_V4L2_TEST_P1_TEST_V1_H_
#define HW_SENSOR_SAL_MGR_MC_V4L2_TEST_P1_TEST_V1_H_
#define USE_GTEST

#include <time.h>

#include <map>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include "../MtkCameraV4L2API.h"
#include "../MtkMediaCtrlDef.h"
#include "./ion_buffer.h"
#include "./mtk_cam-fw-stats.h"
#include "./p1_nodeConfig.h"
#ifdef USE_GTEST
#include "gtest/gtest.h"
#endif

/* To test P1 shading function */
#define TEST_P1_SHADING 1
/* enable seninf debug mode, dump IRQ & DEBUG_2 info,
   disable in normal test, otherwise it will cause p1_test fail! */
#define SENINF_DEBUG_MODE 0

#ifndef TRUE
#define TRUE 1
#endif

#ifndef FALSE
#define FALSE 0
#endif
static const int STREAM_NUM = 2;

enum {
  PIPE1 = 0,
  PIPE2,
  PIPE_SENSOR,
};

typedef enum {
  MAIN_CAM = 0,
  SUB_CAM,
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
  SINGLE_RAW = 1,
  DUAL_RAW,
} RawUsage;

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

/* Dip driver Mode select: */
/* MTK_ISP_CTX_MODE_DEBUG_OFF: enable hardware */
/* MTK_ISP_CTX_MODE_DEBUG_BYPASS_JOB_TRIGGER: keep all v4l2 common framework */
/*     flow except trigger hardware operaion */
/* MTK_ISP_CTX_MODE_DEBUG_BYPASS_ALL: By pass all platform-dependent */
/*     v4l2 kernel flow, mark buffer status done right after enqueue IOCTL */
/*     received */
#define MTK_ISP_CTX_MODE_DEBUG_OFF (0)  // Full normal flow
#define MTK_ISP_CTX_MODE_DEBUG_BYPASS_JOB_TRIGGER \
  (1)  // Full normal flow except calling p1 start op
#define MTK_ISP_CTX_MODE_DEBUG_BYPASS_ALL \
  (2)  // Fake enque/deque, mark buffer status done immediately

#define V4L2_CID_PRIVATE_UT_NUM (V4L2_CID_USER_BASE | 0x1001)
#define V4L2_CID_PRIVATE_SET_CTX_MODE_NUM (V4L2_CID_PRIVATE_UT_NUM + 1)

#define V4L2_CID_PRIVATE_P1_NUM (V4L2_CID_USER_BASE + 0x1100)
#define V4L2_CID_PRIVATE_GET_BIN_INFO (V4L2_CID_PRIVATE_P1_NUM + 1)
#define V4L2_CID_PRIVATE_GET_PURE_RAW_INFO (V4L2_CID_PRIVATE_P1_NUM + 2)
#define V4L2_CID_PRIVATE_GET_PROCESS_RAW_INFO (V4L2_CID_PRIVATE_P1_NUM + 3)
#define V4L2_CID_PRIVATE_RAW_PATH (V4L2_CID_PRIVATE_P1_NUM + 4)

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

#define V4L2_EVENT_REQUEST_DRAINED (V4L2_EVENT_PRIVATE_START + 1)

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

struct p1WinSize {
  int w, h;
};

typedef enum {
  TEST_PATTERN,
  NORMAL,
} SensorMode;

typedef struct {
  uint32_t id;
  uint64_t value;
  int32_t request_fd;
} SensorControl;

struct p1_requestFD {
  int FD;
  bool in_use;
};

struct p1_requestFD_pool {
  vector<p1_requestFD> requestFDs;
  int requestFD_index;
  pthread_mutex_t request_lock;
};

class PipeDepolymemt {
 public:
  explicit PipeDepolymemt(int pipe) {
    mPipeId = pipe;
    rawUsage = SINGLE_RAW;
    binSwitch = BIN_AUTO;
    frzRatio = 100;
    m_node_infos.clear();
  }

  int mPipeId;
  RawUsage rawUsage;
  BinSwitch binSwitch;
  int frzRatio;
  std::vector<p1VideoNodeInfo> m_node_infos;
};

class TEST_P1 {
  friend class PipeDepolymemt;

 public:
  TEST_P1() = default;
  explicit TEST_P1(struct p1_info p1info);

  int Int(void);
  int Deint(void);
  int Lunch_ccd(void);
  int CloseMediadev(void);
  int ResetMediadev(void);
  int StreamOff(PipeDepolymemt* pipe);
  int StreamOn(PipeDepolymemt* pipe);
  int QueSensorCtrl(PipeDepolymemt* pipe, int control_id, int control_value);
  int QueStaggerSensorCtrl(PipeDepolymemt* pipe,
                           int control_id,
                           int exp_me,
                           int gain_me);
  int QueHighFPSSensorCtrl(PipeDepolymemt* pipe,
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
  int QueryCap(struct p1VideoNodeInfo& info);
  int QueryFormats(struct p1VideoNodeInfo& info);
  int SetSubdevPadFormat(PipeDepolymemt* pipe, struct p1VideoNodeInfo& info);
  int SetFormat(struct p1VideoNodeInfo& info);
  int ImgSetCrop(struct p1VideoNodeInfo& info);
  int SetupBuffers(struct p1VideoNodeInfo& info);
  int SetSensorControl(int control_id,
                       int control_value,
                       std::shared_ptr<MediaEntity> entity);
  int SetSenifControl(int control_id,
                      int control_value,
                      std::shared_ptr<MediaEntity> entity);
  int ConfigRes(PipeDepolymemt* pipe);
  int ConfigSensor(PipeDepolymemt* pipe);
  int ConfigPipe(PipeDepolymemt* pipe);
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
  void ConfigStreamBuffer(PipeDepolymemt* pipe);
  void SetupStreamBuffer(PipeDepolymemt* pipe);
  void MetaInConfig(struct p1VideoNodeInfo& nodeInfo);
  auto readInputMeta(mtk_cam_uapi_meta_raw_stats_cfg* meta_config);
  void loadMetaConfig(mtk_cam_uapi_meta_raw_stats_cfg* meta_config);
  int VideoNodeSubscribeevent(std::shared_ptr<MediaEntity> Entity, int event);
  int VideoNodeUnsubscribeevent(std::shared_ptr<MediaEntity> Entity, int event);
  int VideoNodeDeqevent(std::shared_ptr<MediaEntity> Entity);
  int VideoNodeDeqeventReqDrained(std::shared_ptr<MediaEntity> Entity);
  p1WinSize testmdlSize(void);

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
  int VideoNodeSetCrop(std::shared_ptr<MediaEntity> videoDevEntity,
                       struct v4l2_selection& crop);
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

 public:
  MtkCameraV4L2API* mtkV4l2Cam_;

  int m_enflags;
  vector<std::shared_ptr<MediaEntity>> m_mediaEntity;
  struct media_v2_topology m_mdevtopology;

  unsigned int m_num_buffers;
  unsigned int m_capture_num;
  SensorMode mSensorMode;
  unsigned int hasdumpbuf;
  int mdev_index;
  int planeinx;
  bool timer_clear;
  bool timer_timeout;
  bool test_is_running;
  unsigned int enqueued_request_num;
  int staggerExposureNums;
  int subsample_ratio;
  struct p1_requestFD_pool* p_requestfd_pool;
  std::string dump_prefix = "/data/";

 private:
  struct ion_info ionInfo;
  struct p1_requestFD_pool requestfd_pool;

  const std::string mdev_name = "mtk-cam";
  const std::string hub_name = "mtk-cam raw-0";
  const std::string rawi2_source_name = "mtk-cam raw-0 rawi-2";
  const std::string tunig_source_name = "mtk-cam raw-0 meta-input";
  const std::string tunig_sink1_name = "mtk-cam raw-0 partial-meta-0";
  const std::string tunig_sink2_name = "mtk-cam raw-0 partial-meta-1";
  const std::string tunig_sink3_name = "mtk-cam raw-0 partial-meta-2";
  const std::string imgo_sink_name = "mtk-cam raw-0 main-stream";
  const std::string yuvo1_sink_name = "mtk-cam raw-0 yuvo-1";
  const std::string yuvo2_sink_name = "mtk-cam raw-0 yuvo-2";
  const std::string yuvo3_sink_name = "mtk-cam raw-0 yuvo-3";
  const std::string yuvo4_sink_name = "mtk-cam raw-0 yuvo-4";
  const std::string yuvo5_sink_name = "mtk-cam raw-0 yuvo-5";
  const std::string rzh1n2to1_sink_name = "mtk-cam raw-0 rzh1n2to-1";
  const std::string rzh1n2to2_sink_name = "mtk-cam raw-0 rzh1n2to-2";
  const std::string rzh1n2to3_sink_name = "mtk-cam raw-0 rzh1n2to-3";
  const std::string drzs4no1_sink_name = "mtk-cam raw-0 drzs4no-1";
  const std::string drzs4no2_sink_name = "mtk-cam raw-0 drzs4no-2";
  const std::string drzs4no3_sink_name = "mtk-cam raw-0 drzs4no-3";
  const std::string sv_hub_name = "mtk-cam camsv-0";
  const std::string sv_sink_name = "mtk-cam camsv-0 main-stream";
  const std::string senif_name = "seninf-0";
  const std::string sensor_name = "sensor0";
  const std::string sec_hub_name = "mtk-cam raw-1";
  const std::string sec_rawi2_source_name = "mtk-cam raw-1 rawi-2";
  const std::string sec_tunig_source_name = "mtk-cam raw-1 meta-input";
  const std::string sec_tunig_sink1_name = "mtk-cam raw-1 partial-meta-0";
  const std::string sec_tunig_sink2_name = "mtk-cam raw-1 partial-meta-1";
  const std::string sec_tunig_sink3_name = "mtk-cam raw-1 partial-meta-2";
  const std::string sec_imgo_sink_name = "mtk-cam raw-1 main-stream";
  const std::string sec_yuvo1_sink_name = "mtk-cam raw-1 yuvo-1";
  const std::string sec_yuvo2_sink_name = "mtk-cam raw-1 yuvo-2";
  const std::string sec_yuvo3_sink_name = "mtk-cam raw-1 yuvo-3";
  const std::string sec_yuvo4_sink_name = "mtk-cam raw-1 yuvo-4";
  const std::string sec_yuvo5_sink_name = "mtk-cam raw-1 yuvo-5";
  const std::string sec_rzh1n2to1_sink_name = "mtk-cam raw-1 rzh1n2to-1";
  const std::string sec_rzh1n2to2_sink_name = "mtk-cam raw-1 rzh1n2to-2";
  const std::string sec_rzh1n2to3_sink_name = "mtk-cam raw-1 rzh1n2to-3";
  const std::string sec_drzs4no1_sink_name = "mtk-cam raw-1 drzs4no-1";
  const std::string sec_drzs4no2_sink_name = "mtk-cam raw-1 drzs4no-2";
  const std::string sec_drzs4no3_sink_name = "mtk-cam raw-1 drzs4no-3";
  const std::string sec_sv_hub_name = "mtk-cam camsv-1";
  const std::string sec_sv_sink_name = "mtk-cam camsv-1 main-stream";
  const std::string sec_senif_name = "seninf-1";
  const std::string sec_sensor_name = "sensor1";

  const MediaCtrl_P1Topology completeTopology_ = {
      MEDIA_CONTROLLER_P1_Unused,
      mdev_name,
      hub_name,
      rawi2_source_name,
      tunig_source_name,
      tunig_sink1_name,
      tunig_sink2_name,
      tunig_sink3_name,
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
      sv_hub_name,
      sv_sink_name,
      senif_name,
      sensor_name,
      sec_hub_name,
      sec_rawi2_source_name,
      sec_tunig_source_name,
      sec_tunig_sink1_name,
      sec_tunig_sink2_name,
      sec_tunig_sink3_name,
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
      sec_sv_hub_name,
      sec_sv_sink_name,
      sec_senif_name,
      sec_sensor_name,
  };

  const MediaCtrl_P1Topology singleMainTopology_ = {
      MEDIA_CONTROLLER_P1_Unused,
      mdev_name,
      hub_name,
      rawi2_source_name,
      tunig_source_name,
      tunig_sink1_name,
      tunig_sink2_name,
      tunig_sink3_name,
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
      sv_hub_name,
      sv_sink_name,
      senif_name,
      sensor_name,
  };

  const MediaCtrl_P1Topology singleSubTopology_ = {
      MEDIA_CONTROLLER_P1_Unused,
      mdev_name,
      sec_hub_name,
      sec_rawi2_source_name,
      sec_tunig_source_name,
      sec_tunig_sink1_name,
      sec_tunig_sink2_name,
      sec_tunig_sink3_name,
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
      sec_sv_hub_name,
      sec_sv_sink_name,
      sec_senif_name,
      sec_sensor_name,
  };

  const MediaCtrl_P1Topology entitySet_[STREAM_NUM + 1] = {
      singleMainTopology_,
      singleSubTopology_,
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
  };

  EntityMap entityMapper_[STREAM_NUM];
};

struct p1_info {
  unsigned int num_buffers;
  unsigned int loopcount_num;
  unsigned int dumpbuf;
};

#endif  // HW_SENSOR_SAL_MGR_MC_V4L2_TEST_P1_TEST_V1_H_
