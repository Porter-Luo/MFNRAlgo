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
#ifndef HW_SENSOR_SAL_MGR_MC_V4L2_TEST_P1_TEST_H_
#define HW_SENSOR_SAL_MGR_MC_V4L2_TEST_P1_TEST_H_

#define LOG_TAG "P1"

#include <time.h>

#include <map>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include "MtkCameraV4L2API.h"
#include "gtest/gtest.h"
#include "v4l2_test/mtk_cam-fw-stats.h"

#ifdef LOG_TAG
#endif

/* To test P1 shading function */
#define TEST_P1_SHADING 1
/* enable seninf debug mode, dump IRQ & DEBUG_2 info,
   disable in normal test, otherwise it will cause p1_test fail! */
#define SENINF_DEBUG_MODE 0
#define SZ_1K 1024

#ifndef TRUE
#define TRUE 1
#endif

#ifndef FALSE
#define FALSE 0
#endif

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

#define V4L2_CID_ENGINE_RESOURCE_USAGE_LIMITATION \
  (V4L2_CID_IMAGE_PROC_CLASS_BASE + 6)
#define V4L2_CID_BIN_LIMITATION (V4L2_CID_IMAGE_PROC_CLASS_BASE + 7)
#define V4L2_CID_FRZ_LIMITATION (V4L2_CID_IMAGE_PROC_CLASS_BASE + 8)
#define V4L2_CID_RESOURCE_PLAN_POLICY (V4L2_CID_IMAGE_PROC_CLASS_BASE + 9)
#define TESTMODELSIZE_W 2592
#define TESTMODELSIZE_H 1944

typedef enum {
  P1_BUF_META_IN = 0,
  P1_BUF_META_OUT_0,
  P1_BUF_META_OUT_1,
  P1_BUF_META_OUT_2,
  P1_BUF_IMGO_OUT,
  P1_BUF_RRZO_OUT,
  P1_BUF_YUVO_OUT,
  P1_BUF_CRZO1_OUT,
  P1_BUF_CRZO2_OUT,
  P1_BUF_RSSO2_OUT,
} P1_BUF_TYPE;

struct p1WinSize {
  int w, h;
};

struct p1VideoNodeInfo {
  enum v4l2_memory memory_type;
  unsigned int width;
  unsigned int height;
  unsigned int stride;
  unsigned int sizeimage;
  unsigned int pixelformat;
  int32_t request_fd;
  vector<vector<int>> buffds;
  struct {
    int32_t left;
    int32_t top;
    int32_t width;
    int32_t height;
  } crop;
};

struct p1TestSettings {
  unsigned int sensorselect;
  unsigned int mdevtagcase;
  unsigned int num_buffers;
  unsigned int hasTuning;
  unsigned int debugmode;
  unsigned int loopcount_num;
  unsigned int dumpbuf;
};

struct p1_requestFD {
  int FD;
  bool in_use;
};

struct p1_requestFD_pool {
  vector<p1_requestFD> requestFDs;
  int requestFD_index;
  pthread_mutex_t request_lock;
};

class TEST_P1 {
 public:
  TEST_P1() : m_hasRRZO(FALSE), m_hasTuning(FALSE) { m_mediaEntity.clear(); }
  explicit TEST_P1(struct p1_info p1info);

  int Lunch_ccd(void);
  int SetMediaController(void);
  int CloseMediadev(void);
  int ResetMediadev(void);
  int StreamOff(void);
  int StreamOn(void);
  int IMGOPutFrame(void);
  int AllocateRequestFDs(void);
  int QueueRequestFD(void);
  int ReInitRequestFD(int request_fd_index);
  bool IsRequestFDAvailable(void);
  int IncreaseRequestFDIndex(void);
  int CloseRequestFDs(void);
  int RequestFD(int request_fd_index);
  int CurrentBufferIndex(void);
  int IMGOGrabFrame(void);
  int ProcEgnSubscribeEvent(void);
  int ProcEgnDequeueEvent(void);
  int MetaQueryCap(P1_BUF_TYPE buf_type);
  int MetaQueryFormats(P1_BUF_TYPE buf_type);
  int MetaSetFormat(P1_BUF_TYPE buf_type, struct p1VideoNodeInfo& IMGO_info);
  int MetaSetupBuffers(P1_BUF_TYPE buf_type, enum v4l2_memory memory_type);
  int IMGOQueryCap(P1_BUF_TYPE buf_type);
  int IMGOQueryFormats(P1_BUF_TYPE buf_type);
  int IMGOSetFormat(P1_BUF_TYPE buf_type, struct p1VideoNodeInfo& IMGO_info);
  int ImgSetCrop(P1_BUF_TYPE buf_type, struct p1VideoNodeInfo& info);
  int IMGOSetupBuffers(P1_BUF_TYPE buf_type, enum v4l2_memory memory_type);
  int GetMediaTopology(void);
  int SetSensorFormat(struct v4l2_subdev_format& Format);
  int SetSensorFormat(struct v4l2_subdev_format& Format,
                      std::shared_ptr<MediaEntity> entity);
  int SetSenifFormat(struct v4l2_subdev_format& Format);
  int SetSenifFormat(struct v4l2_subdev_format& Format,
                     std::shared_ptr<MediaEntity> entity);
  int SetProcEgnFormat(struct v4l2_subdev_format& Format);
  int GetProcEgnFormat(struct v4l2_subdev_format& Format);
  int SetSensorControl(int control_id, int control_value);
  int SetSensorControl(int control_id,
                       int control_value,
                       std::shared_ptr<MediaEntity> entity);
  int SetSenifControl(int control_id, int control_value);
  int SetSenifControl(int control_id,
                      int control_value,
                      std::shared_ptr<MediaEntity> entity);
  int SetupTopology(void);
  int GetMediaEntities(void);
  int SetupLinks(bool store_only);
  int EnableLink(const char* src_name, const char* sink_name);
  int DisableLink(const char* src_name, const char* sink_name);
  int InitIonBuffer(void);
  void UnInitIonBuffer(void);
  int AllocateIonBuffers(P1_BUF_TYPE buf_type, unsigned int size);
  int FreeIonBuffers(P1_BUF_TYPE buf_type, unsigned int size);
  void SetTimerTimeout(int delay);
  void TimerStop();
  std::shared_ptr<MediaEntity> GetSensor1();
  std::shared_ptr<MediaEntity> GetSensor2();
  std::shared_ptr<MediaEntity> GetSeninf1();
  std::shared_ptr<MediaEntity> GetSeninf2();
  int SubVideoNodeGetControl(std::shared_ptr<MediaEntity> Entity,
                             int control_id,
                             int* control_value);
  int SubVideoNodeSetControl(std::shared_ptr<MediaEntity> Entity,
                             int control_id,
                             int control_value,
                             int request_fd);
  void MetaInConfig(int tg_w = TESTMODELSIZE_W, int tg_h = TESTMODELSIZE_H);
  auto readInputMeta(mtk_cam_uapi_meta_raw_stats_cfg* meta_config);
  void loadMetaConfig(mtk_cam_uapi_meta_raw_stats_cfg* meta_config,
                      int tg_w,
                      int tg_h);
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
  int VideoNodeSetupBuffers(std::shared_ptr<MediaEntity> Entity,
                            enum v4l2_memory memory_type);
  int VideoNodeSetupIonBuffers(std::shared_ptr<MediaEntity> Entity);
  int VideoNodeBufRelease(std::shared_ptr<MediaEntity> Entity,
                          enum v4l2_memory memory_type);
  int VideoNodeStart(std::shared_ptr<MediaEntity> Entity);
  int VideoNodePutFrame(std::shared_ptr<MediaEntity> Entity,
                        V4L2Buffer& buffer);
  int VideoNodeGrabFrame(std::shared_ptr<MediaEntity> Entity,
                         V4L2Format& v4l2_fmt,
                         string name,
                         vector<void*> mapped);
  int VideoNodeUnmapMem(std::shared_ptr<MediaEntity> Entity,
                        vector<void*> addr);
  int VideoNodeStop(std::shared_ptr<MediaEntity> Entity);
  int VideoNodeEnumFramesizes(std::shared_ptr<MediaEntity> Entity);

 public:
  MtkCameraV4L2API* m_mtklibv4l2inst;

  MediaDeviceTag m_mdevtag;
  int m_enflags;
  bool m_hasTuning;
  bool m_hasRRZO;
  bool m_hasYUVO;
  bool m_hasCRZO1;
  bool m_hasCRZO2;
  bool m_hasRSSO2;

  vector<std::shared_ptr<MediaEntity>> m_mediaEntity;
  struct media_v2_topology m_mdevtopology;

  unsigned int m_num_buffers;
  unsigned int m_capture_num;
  p1VideoNodeInfo m_metain_info;
  p1VideoNodeInfo m_metaout0_info;
  p1VideoNodeInfo m_metaout1_info;
  p1VideoNodeInfo m_metaout2_info;
  p1VideoNodeInfo m_IMGO_info;
  p1VideoNodeInfo m_RRZO_info;
  p1VideoNodeInfo m_YUVO_info;
  p1VideoNodeInfo m_CRZO1_info;
  p1VideoNodeInfo m_CRZO2_info;
  p1VideoNodeInfo m_RSSO2_info;

  unsigned int hasdumpbuf;
  unsigned int sensorselect;
  int extfd;
  int p1_fd[3];
  int sd_fd[3];
  int seninf_fd[3];
  int mdev_index;
  int planeinx;
  int enqueued_buffer_sets_second;
  bool timer_clear;
  bool timer_timeout;
  bool test_is_running;
  unsigned int enqueued_request_num;
  struct p1_requestFD_pool* p_requestfd_pool;

  std::string dump_prefix = "/data/";
  std::shared_ptr<MediaEntity> Entityhub;
  std::shared_ptr<MediaEntity> EntitySensor;
  std::shared_ptr<MediaEntity> EntitySenIf;
  std::shared_ptr<MediaEntity> EntityMetain;
  std::shared_ptr<MediaEntity> EntityMetaout0;
  std::shared_ptr<MediaEntity> EntityMetaout1;
  std::shared_ptr<MediaEntity> EntityMetaout2;

  std::shared_ptr<MediaEntity> EntityIMGO;
  std::shared_ptr<MediaEntity> EntityRRZO;
  std::shared_ptr<MediaEntity> EntityYUVO;
  std::shared_ptr<MediaEntity> EntityCRZO1;
  std::shared_ptr<MediaEntity> EntityCRZO2;
  std::shared_ptr<MediaEntity> EntityRSSO2;

  std::shared_ptr<MediaEntity> Entityhub2;
  std::shared_ptr<MediaEntity> EntitySensor2;
  std::shared_ptr<MediaEntity> EntitySenIf2;
  std::shared_ptr<MediaEntity> EntityMetain2;
  std::shared_ptr<MediaEntity> EntityMetaout0_2;
  std::shared_ptr<MediaEntity> EntityMetaout1_2;
  std::shared_ptr<MediaEntity> EntityMetaout2_2;
  std::shared_ptr<MediaEntity> EntityIMGO_2;
  std::shared_ptr<MediaEntity> EntityRRZO_2;
  std::shared_ptr<MediaEntity> EntityYUVO_2;
  std::shared_ptr<MediaEntity> EntityCRZO1_2;
  std::shared_ptr<MediaEntity> EntityCRZO2_2;
  std::shared_ptr<MediaEntity> EntityRSSO2_2;

 private:
  int ionDrv[2];
  int ion_heap_id;
  vector<int> imgo_dma_fd[2];
  vector<int> rrzo_dma_fd[2];
  vector<int> yuvo_dma_fd[2];
  vector<int> crzo1_dma_fd[2];
  vector<int> crzo2_dma_fd[2];
  vector<int> rsso2_dma_fd[2];
  vector<int> metain_dma_fd[2];
  vector<int> metaout0_dma_fd[2];
  vector<int> metaout1_dma_fd[2];
  vector<int> metaout2_dma_fd[2];

  vector<V4L2Buffer> IMGO_bufpool[2];
  vector<V4L2Buffer> RRZO_bufpool[2];
  vector<V4L2Buffer> YUVO_bufpool[2];
  vector<V4L2Buffer> CRZO1_bufpool[2];
  vector<V4L2Buffer> CRZO2_bufpool[2];
  vector<V4L2Buffer> RSSO2_bufpool[2];
  vector<V4L2Buffer> metain_bufpool[2];
  vector<V4L2Buffer> metaout0_bufpool[2];
  vector<V4L2Buffer> metaout1_bufpool[2];
  vector<V4L2Buffer> metaout2_bufpool[2];

  vector<void*> IMGO_mapped[2];
  vector<void*> RRZO_mapped[2];
  vector<void*> YUVO_mapped[2];
  vector<void*> CRZO1_mapped[2];
  vector<void*> CRZO2_mapped[2];
  vector<void*> RSSO2_mapped[2];
  vector<void*> metain_mapped[2];
  vector<void*> metaout0_mapped[2];
  vector<void*> metaout1_mapped[2];
  vector<void*> metaout2_mapped[2];

  V4L2Format IMGO_fmt[2];
  V4L2Format RRZO_fmt[2];
  V4L2Format YUVO_fmt[2];
  V4L2Format CRZO1_fmt[2];
  V4L2Format CRZO2_fmt[2];
  V4L2Format RSSO2_fmt[2];
  V4L2Format metain_fmt[2];
  V4L2Format metaout0_fmt[2];
  V4L2Format metaout1_fmt[2];
  V4L2Format metaout2_fmt[2];

  vector<int> m_request_fd_pool;
  vector<int> m_request_fd_first_pool;
  vector<int> m_request_fd_second_pool;

  pthread_mutex_t request_lock;
  int requestFD_index;
  struct p1_requestFD_pool requestfd_pool;
};

struct p1_info {
  unsigned int mdevtagcase;
  unsigned int hasTuning;
  unsigned int num_buffers;
  unsigned int loopcount_num;
  unsigned int sensorW;
  unsigned int sensorH;
  unsigned int dumpbuf;
  int extfd;
};

int TestInt(TEST_P1* pTEST_P1);
int TestDeint(TEST_P1* pTEST_P1);
#endif  // HW_SENSOR_SAL_MGR_MC_V4L2_TEST_P1_TEST_H_
