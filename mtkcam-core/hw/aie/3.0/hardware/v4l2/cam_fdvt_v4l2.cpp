/*
 * Copyright (C) 2019 MediaTek Inc.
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

#include "hardware/v4l2/cam_fdvt_v4l2.h"

#include <utils/StrongPointer.h>
#include <mtkcam-interfaces/utils/std/common.h>
#include <mtkcam-interfaces/def/UITypes.h>
#include <mtkcam-interfaces/utils/imgbuf/IImageBuffer.h>
#include <linux/limits.h>
#include <sys/mman.h>
#include <sys/prctl.h>
#include <sys/time.h>
#include <sys/stat.h>
#include <assert.h>
#include <unistd.h>
#include <stdio.h>
#include <stdlib.h>
#include <fcntl.h>


#include <string.h>
#include <errno.h>
#include <getopt.h>
#include <poll.h>
#include <condition_variable>
#include <mutex>
#include <vector>
#include <memory>
#include "stream/log.h"
#include "mtkcam-interfaces/utils/debug/Properties.h"


#define PROPERTY_VALUE_MAX 92  // follow the number in cutils/properties.h

#define CONFIG_SIZE 79520 /* sum up all config size with 32-aligned */
#define NETWORK_SIZE 5616960 /* sum up all network size with 32-aligned */
#define AIE_ALIGN 32 /* needed since isp7s */
#define MAX_ENQUE_FRAME_NUM 10

#define ROUND_UP(m, n) (((m) + (n) - 1) / (n)) * (n)

#ifdef FD_MODEL_VERSION_2318504
#define FD_VERSION 2318504
#include "aie_mp_fw_7sp/config/all_header.h"
#include "aie_mp_fw_7sp/kernel/all_header.h"
#include "aie_mp_fw_7sp/fldmodel/all_header.h"
#else
#define FD_VERSION 2138050
#include "aie_mp_fw/config/all_header.h"
#include "aie_mp_fw/kernel/all_header.h"
#include "aie_mp_fw/fldmodel/all_header.h"
#endif

#define ATTR_VERSION 1929401
#define FLD_VERSION 1520011
#define LANDMARK_COUNT 11

#ifdef LOG_TAG
#undef LOG_TAG
#endif
#define LOG_TAG "AIE_V"

#undef DBG_LOG_TAG /* Decide a Log TAG for current file. */
#define DBG_LOG_TAG LOG_TAG

#define CLEAR(x) memset(&(x), 0, sizeof(x))

#define MY_LOGV(fmt, arg...)      \
  do {                            \
    if (g_isV4L2LogEnable >= 3) { \
      BASE_LOG_INF(fmt, ##arg);   \
    }                             \
  } while (0)
#define MY_LOGD(fmt, arg...)      \
  do {                            \
    if (g_isV4L2LogEnable >= 2) { \
      BASE_LOG_INF(fmt, ##arg);   \
    }                             \
  } while (0)
#define MY_LOGI(fmt, arg...)      \
  do {                            \
    if (g_isV4L2LogEnable >= 1) { \
      BASE_LOG_INF(fmt, ##arg);   \
    }                             \
  } while (0)
#define MY_LOGE(fmt, arg...)      \
  do {                            \
    if (g_isV4L2LogEnable >= 0) { \
      BASE_LOG_INF(fmt, ##arg);   \
    }                             \
  } while (0)

/******************************************************************************
 *
 *****************************************************************************/
//-------------------------------------------//
//  Global face detection related parameter  //
//-------------------------------------------//
#define MTK_V4L2_FMT_NOT_SUPPORT 0
#define MAX_SCAN_DEV_COUNT 32

#define MAX_V4L2_CONTROL 4
#define MAX_OUTPUT_BUFFER_NUM 1

#define MEDIA_FD_DEVICE_MODEL "mtk-aie-5.3"
#define MEDIA_FD_ENITY_NAME "mtk-aie-5.3-source"

/******************************************************************************
 *
 ******************************************************************************/
static std::mutex g_FDInitMutex;
static bool g_IsStreamOn = false;
static int g_UserCount = 0;
static int g_enqframeIdx = 0;
static int g_deqframeIdx = 0;
int g_isV4L2LogEnable = 0;
int16_t g_init_thrd;
std::shared_ptr<mcam::IImageBuffer> g_pImgBuf = nullptr;
std::shared_ptr<mcam::IImageBuffer> g_pImgBufModel = nullptr;
std::shared_ptr<mcam::IImageBuffer> g_pImgBufConfig = nullptr;
int g_params_fd = 0;
int g_model_fd = 0;
int g_config_fd = 0;
struct mtk_aie_init_para g_init_param;
std::mutex g_mtx;
std::condition_variable g_cv;

/******************************************************************************
 * Data structure
 *****************************************************************************/
struct buffer {
  void* start;
  size_t length;
};

struct fdvt_device {
  int fd = -1;
  struct buffer* bufs[2];
  int bufs_mapped_cnt[2];
};

struct fdvt_inport_info {
  unsigned int fmt;
  unsigned int width;
  unsigned int height;
  unsigned int stride;
};

struct fdvt_system {
  char match_name[MATCH_NAME_STR_SIZE_MAX];
  struct fdvt_device node;
  struct fdvt_inport_info in_port_info;
  struct v4l2_format v4l2_fmt_record;
  int media_ctrl_fd;
  int req_fd;
  int req_fd_array[MAX_OUTPUT_BUFFER_NUM];
};

typedef struct {
    void *virtAddr;
    int fd;
    unsigned int size;
}AOSP_BUF_INFO;

AOSP_BUF_INFO AOSP_Buffer_Enque;
unsigned Imem_EnquePara_Size;
static struct fdvt_system g_fdvt_ctx;

/******************************************************************************
 * Static local function declear
 ******************************************************************************/
static int xioctl(int fh, int request, void* arg);
static void show_errno(const char* s);
static int set_img_format(int fd,
                          struct v4l2_format* fmt,
                          unsigned int buf_type,
                          unsigned int pixelformat,
                          int width,
                          int height,
                          int strides);
static int get_img_format(int fd,
                          struct v4l2_format* fmt,
                          unsigned int buf_type,
                          unsigned int pixelformat,
                          int width,
                          int height);
static int open_device(const char* dev_name);
static int queue_buf(int fd, unsigned int buf_type, int index);
static int queue_dma_buf(int fd,
                         unsigned int buf_type,
                         int index,
                         int size0,
                         int size1,
                         int req_fd,
                         int dma_fd0,
                         int dma_fd1,
                         int plane_num,
                         int dma_enque_para_fd,
                         int Enque_para_size);
static int stream_on(int fd, unsigned int buf_type);
static void stream_off(int fd, unsigned int buf_type);
static void unmmap_buffer(struct buffer* buffers,
                          unsigned int n_buffers,
                          v4l2_memory mem_type);
static void close_device(int* fd);
static int request_buffers(int fd,
                           unsigned int buf_type,
                           int buf_count,
                           v4l2_memory mem_type);
static int query_map_buffer(int m2m_fd,
                            int req_count,
                            struct buffer** buffer_info,
                            int* mapped_count,
                            unsigned int buf_type,
                            v4l2_memory mem_type);

static int poll_buf(int v4lfd);
static int dequeue_dma_buf(int fd,
                           unsigned buf_type,
                           v4l2_memory mem_type,
                           int plane_num);
static int dequeue_buf(int fd, unsigned buf_type, v4l2_memory mem_type);
static int open_fdvt_media_entities();
static unsigned int get_v4l2_image_format(unsigned char fmt);

static void fill_aie_fw_buffer(uint8_t* &addr);
static void fill_aie_config_buffer(uint8_t* &addr);

std::shared_ptr<mcam::IImageBuffer> AllocateBuf(unsigned int bufsize) {
  mcam::IImageBufferAllocator::ImgParam param(NSCam::eImgFmt_BLOB,
                                              NSCam::MSize(bufsize, 1),
                                              mcam::eBUFFER_USAGE_SW_MASK);
  std::shared_ptr<mcam::IImageBufferHeap> blobHeap =
       mcam::IImageBufferHeapFactory::create("AIE", "aie_buffer", param, true);
  std::shared_ptr<mcam::IImageBuffer> pImgBuf;

  if (blobHeap != NULL) {
    pImgBuf = blobHeap->createImageBuffer();
    if (pImgBuf != NULL) {
      pImgBuf->lockBuf("AIE", mcam::eBUFFER_USAGE_SW_MASK);
    } else {
      MY_LOGE("[ERROR]imgBuf allocation fail!!");
      return nullptr;
    }
  } else {
    MY_LOGE("blobHeap is NULL!!");
    return nullptr;
  }
  memset(reinterpret_cast<void*>(pImgBuf->getBufVA(0)), 0x0,
         pImgBuf->getBufSizeInBytes(0));
  MY_LOGI("[Tina AllocateBuf]fd(0x%x),size(0x%lx),Va(0x%lx)",
  pImgBuf->getFD(0), pImgBuf->getBufSizeInBytes(0),
  pImgBuf->getBufVA(0));
  return pImgBuf;
}

/******************************************************************************
 * FDVT Function
 *****************************************************************************/

int FDVT_OpenDriver(FdDrv_init_struct* FdDrv_init, unsigned int* fd_version,
                    unsigned int* attr_version, unsigned int* fld_version,
                    uint16_t* landmark_count) {
  std::lock_guard<std::mutex> lock(g_FDInitMutex);

  char value[PROPERTY_VALUE_MAX] = {'\0'};
  uint8_t* start_addr;

  NSCam::Utils::Properties::property_get("vendor.fdvt.v4l2.info", value, "0");
  g_isV4L2LogEnable = 0;
  if (g_UserCount == 0) {
    MY_LOGE("FDVT_Init, HW FD Open CLK\n");
    g_fdvt_ctx.node.bufs[0] = g_fdvt_ctx.node.bufs[1] = nullptr;
    g_fdvt_ctx.node.fd = g_fdvt_ctx.req_fd = g_fdvt_ctx.media_ctrl_fd = -1;

    for (int i = 0; i < MAX_OUTPUT_BUFFER_NUM; i++)
      g_fdvt_ctx.req_fd_array[i] = -1;

    g_enqframeIdx = 0;
    g_deqframeIdx = 0;

    int ret = open_fdvt_media_entities();
    if (S_Detection_OK != ret) {
      MY_LOGE("FDVT_IOCTL_OpenDriver failed");
      return E_Init_Open_Fail;
    }

    g_init_param.feature_threshold = FdDrv_init->feature_threshold;
    g_init_param.is_secure = FdDrv_init->is_secure;
    g_init_param.max_img_height = FdDrv_init->src_max_height;
    g_init_param.max_img_width = FdDrv_init->src_max_width;
    g_init_param.pyramid_height = FdDrv_init->src_pyramid_height;
    g_init_param.pyramid_width = FdDrv_init->src_pyramid_width;

    g_pImgBufConfig = AllocateBuf(CONFIG_SIZE);
    if (g_pImgBufConfig != nullptr) {
      start_addr = reinterpret_cast<uint8_t*>(g_pImgBufConfig->getBufVA(0));
      fill_aie_config_buffer(start_addr);
      g_pImgBufConfig->syncCache();
      g_config_fd = g_pImgBufConfig->getFD(0);
    } else {
      return E_Init_Config_Fail;
    }

    g_pImgBufModel = AllocateBuf(NETWORK_SIZE);
    if (g_pImgBufModel != nullptr) {
      start_addr = reinterpret_cast<uint8_t*>(g_pImgBufModel->getBufVA(0));
      fill_aie_fw_buffer(start_addr);
      g_pImgBufModel->syncCache();
      g_model_fd = g_pImgBufModel->getFD(0);
    } else {
      return E_Init_Model_Fail;
    }

    ++g_UserCount;
  } else if (g_UserCount < 0) {
    MY_LOGE("FDVT UserCount(%d) < 0", g_UserCount);
    return E_Init_Param_Fail;
  }

  *fd_version = FD_VERSION;
  *attr_version = ATTR_VERSION;
  *fld_version = FLD_VERSION;
  *landmark_count = LANDMARK_COUNT;

  return g_UserCount;
}

void FDVT_Close_Driver() {
  if (g_IsStreamOn == true) {
    if (g_fdvt_ctx.node.fd > 0) {
      stream_off(g_fdvt_ctx.node.fd, V4L2_BUF_TYPE_META_CAPTURE);
      stream_off(g_fdvt_ctx.node.fd, V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE);
    }

    if (g_fdvt_ctx.node.bufs[1] != nullptr) {
      unmmap_buffer(g_fdvt_ctx.node.bufs[1], g_fdvt_ctx.node.bufs_mapped_cnt[1],
                    V4L2_MEMORY_MMAP);
      g_fdvt_ctx.node.bufs[1] = nullptr;
    }

    if (g_fdvt_ctx.node.fd > 0) {
      request_buffers(g_fdvt_ctx.node.fd, V4L2_BUF_TYPE_META_CAPTURE, 0,
                      V4L2_MEMORY_MMAP);
      request_buffers(g_fdvt_ctx.node.fd, V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE, 0,
                      V4L2_MEMORY_DMABUF);
    }
    MY_LOGI("unmap buffer");
    g_IsStreamOn = false;
    /*free buf*/
    g_pImgBuf->unlockBuf("AIE");
    g_pImgBuf = nullptr;
  }

  if (g_fdvt_ctx.node.fd > 0) {
    close_device(&g_fdvt_ctx.node.fd);
    g_fdvt_ctx.node.fd = -1;
  }

  if (g_fdvt_ctx.req_fd > 0) {
    close_device(&g_fdvt_ctx.req_fd);
    g_fdvt_ctx.req_fd = -1;
  }

  for (int i = 0; i < MAX_OUTPUT_BUFFER_NUM; i++) {
    if (g_fdvt_ctx.req_fd_array[i] > 0) {
      close_device(&g_fdvt_ctx.req_fd_array[i]);
      g_fdvt_ctx.req_fd_array[i] = -1;
    }
  }
  g_enqframeIdx = 0;
  g_deqframeIdx = 0;

  if (g_fdvt_ctx.media_ctrl_fd > 0) {
    close_device(&g_fdvt_ctx.media_ctrl_fd);
    g_fdvt_ctx.media_ctrl_fd = -1;
  }

  g_pImgBufConfig->unlockBuf("AIE");
  g_pImgBufConfig = nullptr;

  g_pImgBufModel->unlockBuf("AIE");
  g_pImgBufModel = nullptr;
}

int FDVT_CloseDriver() {
  std::lock_guard<std::mutex> lock(g_FDInitMutex);

  --g_UserCount;
  if (g_UserCount == 0) {
    MY_LOGE("FDVT_Uninit, HW FD Close CLK");
    FDVT_Close_Driver();
  }

  return g_UserCount;
}

int FDVT_Stream_On(FdDrv_input_struct* FdDrv_input) {
  struct v4l2_format v4l2_fmt_in;
  int meta_out_buf_cnt = 0;
  int ret;

  g_fdvt_ctx.in_port_info.fmt = get_v4l2_image_format(FdDrv_input->src_img_fmt);

  MY_LOGE("img fmt: %d, v4l2 img fmt: 0x%x", FdDrv_input->src_img_fmt,
          g_fdvt_ctx.in_port_info.fmt);

  /* set default image size to avoid v4l2 check for multi-muser usage*/
  g_fdvt_ctx.in_port_info.width = 10;
  g_fdvt_ctx.in_port_info.height = 10;
  g_fdvt_ctx.in_port_info.stride = 10;

  ret = set_img_format(
      g_fdvt_ctx.node.fd, &v4l2_fmt_in, V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE,
      g_fdvt_ctx.in_port_info.fmt, g_fdvt_ctx.in_port_info.width,
      g_fdvt_ctx.in_port_info.height, g_fdvt_ctx.in_port_info.stride);
  if (ret) {
    MY_LOGE("set_img_format fail");
    return ret;
  }

  request_buffers(g_fdvt_ctx.node.fd, V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE,
                  MAX_OUTPUT_BUFFER_NUM, V4L2_MEMORY_DMABUF);

  meta_out_buf_cnt =
      request_buffers(g_fdvt_ctx.node.fd, V4L2_BUF_TYPE_META_CAPTURE,
                      MAX_OUTPUT_BUFFER_NUM, V4L2_MEMORY_MMAP);

  ret = query_map_buffer(g_fdvt_ctx.node.fd, meta_out_buf_cnt,
                         &g_fdvt_ctx.node.bufs[1],
                         &g_fdvt_ctx.node.bufs_mapped_cnt[1],
                         V4L2_BUF_TYPE_META_CAPTURE, V4L2_MEMORY_MMAP);
  if (ret) {
    MY_LOGE("query_map_buffer fail");
    goto map_buf;
  }

  ret = stream_on(g_fdvt_ctx.node.fd, V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE);
  if (ret) {
    MY_LOGE("stream_on: outupt fail");
    goto streamon_out;
  }
  ret = stream_on(g_fdvt_ctx.node.fd, V4L2_BUF_TYPE_META_CAPTURE);
  if (ret) {
    MY_LOGE("stream_on: capture fail");
    goto streamon_cap;
  }

  for (int i = 0; i < MAX_OUTPUT_BUFFER_NUM; i++) {
    ret = xioctl(g_fdvt_ctx.media_ctrl_fd, MEDIA_IOC_REQUEST_ALLOC,
                 &g_fdvt_ctx.req_fd_array[i]);
    if (ret) {
      MY_LOGD("MEDIA_IOC_REQUEST_ALLOC fail");
      goto request_alloc;
    }
    MY_LOGD("req_fd: 0x%x", g_fdvt_ctx.req_fd_array[i]);
  }

  return ret;

request_alloc:
  for (int i = 0; i < MAX_OUTPUT_BUFFER_NUM; i++) {
    if (g_fdvt_ctx.req_fd_array[i] > 0) {
      close_device(&g_fdvt_ctx.req_fd_array[i]);
      g_fdvt_ctx.req_fd_array[i] = -1;
    }
  }
  stream_off(g_fdvt_ctx.node.fd, V4L2_BUF_TYPE_META_CAPTURE);

streamon_cap:
  stream_off(g_fdvt_ctx.node.fd, V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE);

streamon_out:
  unmmap_buffer(g_fdvt_ctx.node.bufs[1], g_fdvt_ctx.node.bufs_mapped_cnt[1],
                V4L2_MEMORY_MMAP);
  g_fdvt_ctx.node.bufs[1] = nullptr;

map_buf:
  request_buffers(g_fdvt_ctx.node.fd, V4L2_BUF_TYPE_META_CAPTURE, 0,
                  V4L2_MEMORY_MMAP);
  request_buffers(g_fdvt_ctx.node.fd, V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE, 0,
                  V4L2_MEMORY_DMABUF);

  return ret;
}

int FDVT_Enque(FdDrv_input_struct* FdDrv_input, int plane0Fd, int plane1Fd) {
  static struct v4l2_format v4l2_fmt_in;
  int ret;
  int image_plane_size[2];
  unsigned int v4l2_fmt;

  if (g_IsStreamOn == false) {
    ret = FDVT_Stream_On(FdDrv_input);
    if (ret)
      return ret;

    g_IsStreamOn = true;
    Imem_EnquePara_Size = sizeof(g_init_param) + sizeof(FdDrv_input_struct);
    g_pImgBuf = AllocateBuf(Imem_EnquePara_Size);

    if (g_pImgBuf != nullptr) {
        memcpy(reinterpret_cast<uint32_t*>(g_pImgBuf->getBufVA(0)),
                (unsigned char*)(&g_init_param),
                sizeof(g_init_param));
        g_pImgBuf->syncCache();
    }
    g_params_fd = g_pImgBuf->getFD(0);

    ret = get_img_format(
      g_fdvt_ctx.node.fd, &v4l2_fmt_in, V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE,
      g_fdvt_ctx.in_port_info.fmt, g_fdvt_ctx.in_port_info.width,
      g_fdvt_ctx.in_port_info.height);
    memcpy(&g_fdvt_ctx.v4l2_fmt_record, &v4l2_fmt_in,
            sizeof(struct v4l2_format));
    if (ret)
      return ret;
  }

  /*without pass*/
  memcpy( (unsigned char*)(g_pImgBuf->getBufVA(0)) +
          sizeof(struct mtk_aie_init_para),
          (unsigned char*)(FdDrv_input), sizeof(FdDrv_input_struct));

  v4l2_fmt = get_v4l2_image_format(FdDrv_input->src_img_fmt);

  if (g_fdvt_ctx.v4l2_fmt_record.fmt.pix_mp.num_planes == 1) {
    if (v4l2_fmt == V4L2_PIX_FMT_NV12)
      image_plane_size[0] = FdDrv_input->src_img_stride *
                            FdDrv_input->src_img_height * 3 / 2;
    else
      image_plane_size[0] = FdDrv_input->src_img_stride *
                            FdDrv_input->src_img_height;
  } else {
    image_plane_size[0] = FdDrv_input->src_img_stride *
                          FdDrv_input->src_img_height;
    if (v4l2_fmt == V4L2_PIX_FMT_NV12M)
      image_plane_size[1] = FdDrv_input->src_img_stride *
                            FdDrv_input->src_img_height / 2;
    else
      image_plane_size[1] = FdDrv_input->src_img_stride *
                            FdDrv_input->src_img_height;
  }

  ret = queue_dma_buf(
      g_fdvt_ctx.node.fd, V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE, g_enqframeIdx,
      image_plane_size[0],
      image_plane_size[1],
      g_fdvt_ctx.req_fd_array[g_enqframeIdx], plane0Fd,
      plane1Fd, g_fdvt_ctx.v4l2_fmt_record.fmt.pix_mp.num_planes,
      g_params_fd, Imem_EnquePara_Size);
  if (ret)
    return ret;

  ret = xioctl(g_fdvt_ctx.req_fd_array[g_enqframeIdx], MEDIA_REQUEST_IOC_QUEUE,
               NULL);
  if (ret)
    return ret;

  ret =
      queue_buf(g_fdvt_ctx.node.fd, V4L2_BUF_TYPE_META_CAPTURE, g_enqframeIdx);
  if (ret)
    return ret;

  g_enqframeIdx = (g_enqframeIdx + 1) % MAX_OUTPUT_BUFFER_NUM;

  return 0;
}

int FDVT_Deque(FdDrv_output_struct** pFdDrv_output) {
  int ret;

  ret = dequeue_dma_buf(g_fdvt_ctx.node.fd, V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE,
                        V4L2_MEMORY_DMABUF,
                        g_fdvt_ctx.v4l2_fmt_record.fmt.pix_mp.num_planes);
  if (ret)
    return ret;

  ret = dequeue_buf(g_fdvt_ctx.node.fd, V4L2_BUF_TYPE_META_CAPTURE,
                    V4L2_MEMORY_MMAP);
  if (ret)
    return ret;

  *pFdDrv_output = reinterpret_cast<FdDrv_output_struct*>(
      g_fdvt_ctx.node.bufs[1][g_deqframeIdx].start);

  ret = xioctl(g_fdvt_ctx.req_fd_array[g_deqframeIdx], MEDIA_REQUEST_IOC_REINIT,
               NULL);
  if (ret)
    return ret;

  g_deqframeIdx = (g_deqframeIdx + 1) % MAX_OUTPUT_BUFFER_NUM;

  return 0;
}

static int config_buffer_dump(void) {
  FILE* fptr = NULL;
  char file_name[512] = "\0";
  int ret = 0;

  ret = snprintf(file_name, sizeof(file_name),
    "/data/vendor/imgsys_dump/aie_config_buf.bin");
  if (ret < 0 || ret >= sizeof(file_name)) {
    MY_LOGE("Fail to write file name");
    return ret;
  }

  if (g_pImgBufConfig == NULL) {
    MY_LOGE("%s, Config buffer is null", __func__);
    return -1;
  }

  fptr = fopen(file_name, "wb+");
  if (fptr == NULL) {
    MY_LOGE("Fail to open file");
    return -1;
  }

  ret = 0;
  if (fwrite(reinterpret_cast<void*>(g_pImgBufConfig->getBufVA(0)),
      1, CONFIG_SIZE, fptr) < CONFIG_SIZE) {
    MY_LOGE("fwrite fail");
    ret = -1;
  }

  if (fclose(fptr) != 0) {
    MY_LOGE("fclose fail");
    ret = -1;
  }

  return ret;
}

int FDVT_Poll() {
  int ret = 0;

  ret = poll_buf(g_fdvt_ctx.node.fd);

  if (ret == 0)
    MY_LOGE("FDVT_Poll timeout: %d", ret);
  else if (ret < 0)
    MY_LOGE("FDVT_Poll error: %d", ret);

  if (ret <= 0)
    if (config_buffer_dump() != 0)
      MY_LOGE("dump aie buffer fail");

  return ret;
}

/******************************************************************************
 * Local function
 *****************************************************************************/
static int xioctl(int fh, int request, void* arg) {
  int r = 0;

  do {
    r = ioctl(fh, request, arg);
  } while (-1 == r && EINTR == errno);

  if (r)
    MY_LOGE("%d error %d:%s", request, errno, strerror(errno));

  return r;
}

static void show_errno(const char* s) {
  MY_LOGE("%s error %d:%s", s, errno, strerror(errno));
}

static int set_img_format(int fd,
                          struct v4l2_format* fmt,
                          unsigned int buf_type,
                          unsigned int pixelformat,
                          int width,
                          int height,
                          int stride) {
  CLEAR(*fmt);

  fmt->type = buf_type;

  /* invalid format params & change to use default format */
  if (pixelformat == MTK_V4L2_FMT_NOT_SUPPORT || width <= 0 || height <= 0) {
    MY_LOGE("Invalid params: apply default params");
    return -1;
  }

  if (pixelformat == V4L2_PIX_FMT_NV16M) {
    fmt->fmt.pix_mp.num_planes = 2;
    fmt->fmt.pix_mp.plane_fmt[0].bytesperline = stride;
    fmt->fmt.pix_mp.plane_fmt[1].bytesperline = stride;
  } else if (pixelformat == V4L2_PIX_FMT_NV61M) {
    fmt->fmt.pix_mp.num_planes = 2;
    fmt->fmt.pix_mp.plane_fmt[0].bytesperline = stride;
    fmt->fmt.pix_mp.plane_fmt[1].bytesperline = stride;
  } else if (pixelformat == V4L2_PIX_FMT_YUYV) {
    fmt->fmt.pix_mp.num_planes = 1;
    fmt->fmt.pix_mp.plane_fmt[0].bytesperline = stride;
  } else if (pixelformat == V4L2_PIX_FMT_YVYU) {
    fmt->fmt.pix_mp.num_planes = 1;
    fmt->fmt.pix_mp.plane_fmt[0].bytesperline = stride;
  } else if (pixelformat == V4L2_PIX_FMT_UYVY) {
    fmt->fmt.pix_mp.num_planes = 1;
    fmt->fmt.pix_mp.plane_fmt[0].bytesperline = stride;
  } else if (pixelformat == V4L2_PIX_FMT_VYUY) {
    fmt->fmt.pix_mp.num_planes = 1;
    fmt->fmt.pix_mp.plane_fmt[0].bytesperline = stride;
  } else if (pixelformat == V4L2_PIX_FMT_GREY) {
    fmt->fmt.pix_mp.num_planes = 1;
    fmt->fmt.pix_mp.plane_fmt[0].bytesperline = stride;
  } else if (pixelformat == V4L2_PIX_FMT_NV12M) {
    fmt->fmt.pix_mp.num_planes = 2;
    fmt->fmt.pix_mp.plane_fmt[0].bytesperline = stride;
    fmt->fmt.pix_mp.plane_fmt[1].bytesperline = stride;
  } else if (pixelformat == V4L2_PIX_FMT_NV12) {
    fmt->fmt.pix_mp.num_planes = 1;
    fmt->fmt.pix_mp.plane_fmt[0].bytesperline = stride;
  } else {
    MY_LOGE("Invalid params fmt:0x%x", fmt->fmt.pix_mp.pixelformat);
    return -1;
  }

  fmt->fmt.pix_mp.pixelformat = pixelformat;
  fmt->fmt.pix_mp.width = width;
  fmt->fmt.pix_mp.height = height;

  if (xioctl(fd, VIDIOC_S_FMT, fmt)) {
    MY_LOGE("Failed to set fmt:0x%x (%d*%d)", fmt->fmt.pix_mp.pixelformat,
            fmt->fmt.pix_mp.width, fmt->fmt.pix_mp.height);
    return -1;
  }

  MY_LOGD("Format set: fmt(0x%x), w(%d), h(%d), plan_num(%d)",
          fmt->fmt.pix_mp.pixelformat, fmt->fmt.pix_mp.width,
          fmt->fmt.pix_mp.height, fmt->fmt.pix_mp.num_planes);

  return 0;
}

static int get_img_format(int fd,
                          struct v4l2_format* fmt,
                          unsigned int buf_type,
                          unsigned int pixelformat,
                          int width,
                          int height) {
  CLEAR(*fmt);

  fmt->type = buf_type;

  if (xioctl(fd, VIDIOC_G_FMT, fmt)) {
    MY_LOGE("Failed to get fmt:%d", fmt->type);
    return -1;
  }

  MY_LOGD("FMT get: fmt(0x%x), w(%d), h(%d), size(%d) size(%d), plan_num(%d)",
          fmt->fmt.pix_mp.pixelformat, fmt->fmt.pix_mp.width,
          fmt->fmt.pix_mp.height, fmt->fmt.pix_mp.plane_fmt[0].sizeimage,
          fmt->fmt.pix_mp.plane_fmt[1].sizeimage, fmt->fmt.pix_mp.num_planes);

  return 0;
}

static int open_device(const char* dev_name) {
  struct stat st;
  int fd = 0;

  MY_LOGD("open_device:%s", dev_name);

  if (-1 == stat(dev_name, &st)) {
    show_errno("stat device");
    exit(EXIT_FAILURE);
  }

  if (!S_ISCHR(st.st_mode)) {
    MY_LOGE("%s is no character device", dev_name);
    exit(EXIT_FAILURE);
  }

  fd = open(dev_name, O_RDWR | O_NONBLOCK, 0);

  if (-1 == fd) {
    show_errno("Cannot open device");
    exit(EXIT_FAILURE);
  }

  return fd;
}

static int queue_dma_buf(int fd,
                         unsigned int buf_type,
                         int index,
                         int size0,
                         int size1,
                         int req_fd,
                         int dma_fd0,
                         int dma_fd1,
                         int plane_num,
                         int dma_enque_para_fd,
                         int Enque_para_size) {
  struct v4l2_buffer buf;
  struct v4l2_plane planes[5];  //  tina add para

  CLEAR(buf);
  CLEAR(planes);

  buf.index = index;
  buf.type = buf_type;
  buf.memory = V4L2_MEMORY_DMABUF;

  if (req_fd > 0) {
    buf.request_fd = req_fd;
    buf.flags |= V4L2_BUF_FLAG_REQUEST_FD;
  }

  if (V4L2_TYPE_IS_MULTIPLANAR(buf_type)) {
    buf.m.planes = planes;

    buf.m.planes[0].m.fd = dma_fd0;
    buf.m.planes[0].bytesused = size0;
    buf.m.planes[0].length = size0;

    if (plane_num == 2) {
      buf.m.planes[1].m.fd = dma_fd1;
      buf.m.planes[1].bytesused = size1;
      buf.m.planes[1].length = size1;
    }

    /* for para buffer */
    buf.m.planes[plane_num].m.fd = dma_enque_para_fd;
    buf.m.planes[plane_num].bytesused = Enque_para_size;
    buf.m.planes[plane_num].length = Enque_para_size;

    /* for config buffer */
    buf.m.planes[plane_num + 1].m.fd = g_config_fd;
    buf.m.planes[plane_num + 1].bytesused = CONFIG_SIZE;
    buf.m.planes[plane_num + 1].length = CONFIG_SIZE;

    /* for network buffer */
    buf.m.planes[plane_num + 2].m.fd = g_model_fd;
    buf.m.planes[plane_num + 2].bytesused = NETWORK_SIZE;
    buf.m.planes[plane_num + 2].length = NETWORK_SIZE;

    buf.length = plane_num + 3;
  }

  if (xioctl(fd, VIDIOC_QBUF, &buf)) {
    MY_LOGE("req_fd:%d dma_fd0:%d, dma_fd1:%d, size0: %d, size1: %d", req_fd,
            dma_fd0, dma_enque_para_fd, size0, Enque_para_size);
    MY_LOGE("config buffer fd:%d size:%d",
            g_config_fd, CONFIG_SIZE);
    MY_LOGE("model buffer fd:%d size:%d",
            g_model_fd, NETWORK_SIZE);
    return -1;
  }

  return 0;
}

static int queue_buf(int fd, unsigned int buf_type, int index) {
  struct v4l2_buffer buf;

  CLEAR(buf);

  buf.type = buf_type;
  buf.memory = V4L2_MEMORY_MMAP;
  buf.index = index;

  if (xioctl(fd, VIDIOC_QBUF, &buf)) {
    MY_LOGE("Failed to queue dma buf buf_type:%d idx:%d", buf_type, index);
    return -1;
  }

  MY_LOGD("VIDIOC_QBUF: fd(%x), type(%d), idx(%d)", fd, buf_type, buf.index);
  return 0;
}

static void stream_off(int fd, unsigned int buf_type) {
  unsigned int type = buf_type;
  int ret;

  ret = xioctl(fd, VIDIOC_STREAMOFF, &type);
  if (ret != 0)
    MY_LOGE("VIDIOC_STREAMOFF(fd:%x) fail, buf type(%d)", fd, buf_type);
  else
    MY_LOGD("VIDIOC_STREAMOFF(fd:%x) success, buf type(%d)", fd, buf_type);
}

static void unmmap_buffer(struct buffer* buffers,
                          unsigned int n_buffers,
                          v4l2_memory mem_type) {
  if (mem_type == V4L2_MEMORY_DMABUF) {
    MY_LOGD("V4L2_MEMORY_DMABUF no need unmap");
    return;
  }
  if (buffers == NULL) {
    MY_LOGE("unmmap NULL Buffer");
    return;
  }

  for (int i = 0; i < n_buffers; ++i) {
    MY_LOGD("munmap %d va %p length %zu", i, buffers[i].start,
            buffers[i].length);
    if (-1 == munmap(buffers[i].start, buffers[i].length)) {
      MY_LOGE("munmap failed(%d), start(%p), length(%zu)", i, buffers[i].start,
              buffers[i].length);
      break;
    }
  }

  free(buffers);
}

static void close_device(int* fd) {
  if (-1 == close(*fd))
    show_errno("close");

  *fd = -1;
}

static int request_buffers(int fd,
                           unsigned int buf_type,
                           int buf_count,
                           v4l2_memory mem_type) {
  struct v4l2_requestbuffers reqbuf;

  CLEAR(reqbuf);

  reqbuf.count = buf_count;
  reqbuf.type = buf_type;
  reqbuf.memory = mem_type;

  if (xioctl(fd, VIDIOC_REQBUFS, &reqbuf)) {
    MY_LOGE("Buffer request cnt:%d type:%d mem:%d", buf_count, buf_type,
            mem_type);
    return 0;
  }
  MY_LOGD("%d buffers requested for fd(%x)", reqbuf.count, fd);

  return reqbuf.count;
}

static int stream_on(int fd, unsigned int buf_type) {
  unsigned int type = buf_type;
  int ret;

  ret = xioctl(fd, VIDIOC_STREAMON, &type);
  if (ret != 0)
    MY_LOGE("VIDIOC_STREAMON(fd:%x) fail, buf type(%d)", fd, buf_type);
  else
    MY_LOGD("VIDIOC_STREAMON(fd:%x) success, buf type(%d)", fd, buf_type);

  return ret;
}

static int query_map_buffer(int fd,
                            int req_count,
                            struct buffer** buffer_info,
                            int* mapped_count,
                            unsigned int buf_type,
                            v4l2_memory mem_type) {
  struct buffer* buffers =
      reinterpret_cast<buffer*>(malloc(req_count * sizeof(buffer)));
  int i = 0;

  if (buffers == NULL) {
    MY_LOGE("query_map_buffer :Error, malloc fail");
    return -1;
  }

  for (i = 0; i < req_count; i++) {
    struct v4l2_buffer buf;
    /* Currently only support 1 plane */
    const int plane_idx = 0;
    struct v4l2_plane planes[1];
    int buf_len;
    int offset = 0;
    CLEAR(buf);
    CLEAR(planes);
    buf.type = buf_type;
    buf.memory = mem_type;
    buf.index = i;

    if (xioctl(fd, VIDIOC_QUERYBUF, &buf) < 0) {
      MY_LOGE("querybuf output %d", i);
      continue;
    }
    if (V4L2_TYPE_IS_MULTIPLANAR(buf_type)) {
      buf_len = buf.m.planes[plane_idx].length;
      offset = buf.m.planes[plane_idx].m.mem_offset;
    } else {
      buf_len = buf.length;
      offset = buf.m.offset;
    }
    MY_LOGD("mmap info: fd(%d), buf_type(%d), offset(%d), size(%d)", fd,
            buf.type, offset, buf_len);
    if (mem_type != V4L2_MEMORY_DMABUF) {
      buffers[i].start =
          mmap(NULL, buf_len, PROT_READ | PROT_WRITE, MAP_SHARED, fd, offset);
      MY_LOGD("Has mapped buffer %d: %p", i, buffers[i].start);
      if (buffers[i].start == MAP_FAILED) {
        MY_LOGE("Error!! Failed to map buffer %d", i);
      }
    }
    buffers[i].length = buf_len;
  }
  *buffer_info = buffers;
  *mapped_count = i;
  if (i != req_count) {
    MY_LOGE("-Error, buffer count: %d, mapped: %d", req_count, i);
    return -1;
  }
  return 0;
}

static int poll_buf(int v4lfd) {
  int ret = 0;
  struct pollfd fds[] = {
      {.fd = v4lfd, .events = POLLPRI | POLLIN | POLLERR},
  };

  /* only listen 1 fd in this test */
  ret = poll(fds, 1, 1000);

  if (ret < 0) {
    MY_LOGE("poll error ret=%d, mFd=%d, error:%s", ret, v4lfd,
            strerror(errno));
    return ret;
  }

  if (ret == 0) {
    MY_LOGE("poll timeout for POLLIN event from FD:%llx, revents%llx",
            (uint64_t)v4lfd, (uint64_t)fds[0].revents);
    return ret;
  }

  if (fds[0].revents & POLLPRI || fds[0].revents & POLLERR) {
    MY_LOGE("poll got other event from FD:0x%llx, revents:0x%llx",
            (uint64_t)v4lfd, (uint64_t)fds[0].revents);
    return -1;
  }

  if (fds[0].revents & POLLIN) {
    MY_LOGD("poll got POLLIN event from FD:0x%llx, revents:0x%llx",
            (uint64_t)v4lfd, (uint64_t)fds[0].revents);
  }

  return ret;
}

/* return the buf idx dequeued */
static int dequeue_dma_buf(int fd,
                           unsigned buf_type,
                           v4l2_memory mem_type,
                           int plane_num) {
  struct v4l2_buffer buf;
  struct v4l2_plane planes[2];
  int ret = 0;
  unsigned int bytes_used = 0;
  unsigned int buf_len = 0;
  unsigned int bytes_used2 = 0;
  unsigned int buf_len2 = 0;

  CLEAR(buf);
  CLEAR(planes);

  // poll_buf(fd);

  buf.type = buf_type;
  buf.memory = mem_type;
  buf.index = 0;

  if (V4L2_TYPE_IS_MULTIPLANAR(buf_type)) {
    buf.m.planes = planes;
    buf.length = plane_num;
  }

  ret = xioctl(fd, VIDIOC_DQBUF, &buf);
  if (ret) {
    MY_LOGE("Fail to dequeue buffer: type(%d), idx(%d)", buf_type, buf.index);
    return -1;
  }

  // for debugging
  if (buf_type == V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE) {
    bytes_used = buf.m.planes[0].bytesused;
    buf_len = buf.m.planes[0].length;

    bytes_used2 = buf.m.planes[1].bytesused;
    buf_len2 = buf.m.planes[1].length;
  } else {
    bytes_used = buf.bytesused;
    buf_len = buf.length;
  }

  MY_LOGD(
      "VIDIOC_DQBUF Done: fd(%x), type(%d), idx(%d), buf.bytesused(%d),"
      " len(%u), buf.bytesused2(%d), len2(%u)",
      fd, buf_type, buf.index, bytes_used, buf_len, bytes_used2, buf_len2);

  return 0;
}

static int dequeue_buf(int fd, unsigned buf_type, v4l2_memory mem_type) {
  struct v4l2_buffer buf;
  struct v4l2_plane planes[1];
  int ret = 0;
  unsigned int bytes_used = 0;
  unsigned int buf_len = 0;

  CLEAR(buf);
  CLEAR(planes);

  // poll_buf(fd);

  buf.type = buf_type;
  buf.memory = mem_type;
  buf.index = 0;

  if (V4L2_TYPE_IS_MULTIPLANAR(buf_type)) {
    buf.m.planes = planes;
    buf.length = 1;
  }

  ret = xioctl(fd, VIDIOC_DQBUF, &buf);
  if (ret) {
    MY_LOGE("Fail to dequeue buffer: type(%d), idx(%d)", buf_type, buf.index);
    return -1;
  }

  // for debugging
  if (buf_type == V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE) {
    bytes_used = buf.m.planes[0].bytesused;
    buf_len = buf.m.planes[0].length;
  } else {
    bytes_used = buf.bytesused;
    buf_len = buf.length;
  }

  MY_LOGD(
      "VIDIOC_DQBUF Done: fd(%x), type(%d), idx(%d), buf.bytesused(%d),"
      " len(%u)",
      fd, buf_type, buf.index, bytes_used, buf_len);

  return 0;
}

static int open_fdvt_media_entities() {
  int media_fd;
  int index = 0;
  int snprintf_ret = 0;
  int ret = 0;
  char device_namee[MATCH_NAME_STR_SIZE_MAX];
  char sys_namee[MATCH_NAME_STR_SIZE_MAX];
  char* lastSlash;
  bool found_media_device = false;
  struct media_device_info info;
  struct media_entity_desc entity;
  for (index = 0; index < MAX_SCAN_DEV_COUNT; index++) {
    snprintf_ret =
    snprintf(device_namee, sizeof(device_namee), "/dev/media%d", index);
    if (snprintf_ret < 0) {
      MY_LOGE("[%d dev] snprintf_ret encode error!!", index);
      return -1;
    }

    media_fd = open(device_namee, O_RDWR);
    if (media_fd < 0) {
      MY_LOGE("Cannot open %s:%d", device_namee, errno);
      return -1;
    }
    MY_LOGD("check %s, fd=%d", device_namee, media_fd);
    ret = xioctl(media_fd, MEDIA_IOC_DEVICE_INFO, &info);
    if (ret < 0) {
      MY_LOGD("Failed to get device info for %s", device_namee);
    } else {
      MY_LOGD("Media Device Info: model:%s", info.model);
      if (!strcmp(MEDIA_FD_DEVICE_MODEL, info.model)) {
        g_fdvt_ctx.media_ctrl_fd = media_fd;
        found_media_device = true;
        break;
      }
    }
    close(media_fd);
  }
  if (!found_media_device) {
    MY_LOGE("Can't found media device");
    return -1;
  }
  index = 0;
  do {
    memset(&entity, 0, sizeof(struct media_entity_desc));
    entity.id = index | MEDIA_ENT_ID_FLAG_NEXT;
    ret = xioctl(media_fd, MEDIA_IOC_ENUM_ENTITIES, &entity);
    if (ret < 0) {
      if (errno == EINVAL)
        break;
    } else {
      /* match the node */
      if (!strcmp(entity.name, MEDIA_FD_ENITY_NAME)) {
        snprintf_ret =
          snprintf(device_namee, sizeof(device_namee), "/sys/dev/char/%d:%d",
                 entity.dev.major, entity.dev.minor);

        if (snprintf_ret < 0) {
          MY_LOGE("[MEDIA_FD_ENITY_NAME]snprintf_ret encode error!!");
          return -1;
        }

        MY_LOGD("entity is found:%s", device_namee);

        ret = readlink(device_namee, sys_namee, sizeof(sys_namee));
        if (ret < 0) {
          MY_LOGD("readlink fail, device_name:%s", device_namee);
          break;
        }

        sys_namee[MATCH_NAME_STR_SIZE_MAX - 1] = '\0';
        lastSlash = strrchr(sys_namee, '/');
        snprintf_ret =
          snprintf(device_namee,
                   sizeof(device_namee), "/dev/%s", lastSlash + 1);
        if (snprintf_ret < 0) {
          MY_LOGE("[sys_namee]snprintf_ret encode error!!");
          return -1;
        }

        MY_LOGD("Devce name is found:%s", device_namee);
        g_fdvt_ctx.node.fd = open_device(device_namee);

        return 0;
      } else {
        index = entity.id + 1;
        MY_LOGD("unknown entity: %s", entity.name);
      }
    }
  } while (ret == 0 && index < MAX_SCAN_DEV_COUNT);
  return -1;
}

static unsigned int get_v4l2_image_format(unsigned char fmt) {
  unsigned int v4l2_img_fmt[10] = {MTK_V4L2_FMT_NOT_SUPPORT, V4L2_PIX_FMT_NV16M,
                                   V4L2_PIX_FMT_NV61M,       V4L2_PIX_FMT_YUYV,
                                   V4L2_PIX_FMT_YVYU,        V4L2_PIX_FMT_UYVY,
                                   V4L2_PIX_FMT_VYUY,        V4L2_PIX_FMT_GREY,
                                   V4L2_PIX_FMT_NV12M,       V4L2_PIX_FMT_NV12};

  return v4l2_img_fmt[fmt % 10];
}

#ifdef FD_MODEL_VERSION_2318504
static void fill_aie_config_7sp(uint8_t* &addr) {
  uint32_t i = 0;

  /* rs config */
  memcpy(addr, fdvt_rs_confi_frame01_7sp, sizeof(fdvt_rs_confi_frame01_7sp));
  addr += ROUND_UP(fdvt_rs_confi_frame01_size, AIE_ALIGN);

  /* yuv2rgb config */
  memcpy(addr, fdvt_yuv2rgb_confi_frame01_7sp,
    sizeof(fdvt_yuv2rgb_confi_frame01_7sp));
  addr += ROUND_UP(fdvt_yuv2rgb_confi_frame01_size, AIE_ALIGN);

  for (i = 0; i < MAX_ENQUE_FRAME_NUM; i++) {
    memcpy(addr, attr_yuv2rgb_confi_frame01_7sp,
      sizeof(attr_yuv2rgb_confi_frame01_7sp));
    addr += ROUND_UP(attr_yuv2rgb_confi_frame01_size, AIE_ALIGN);
  }

  /* fd config */
  memcpy(addr, fdvt_fd_confi_frame01_7sp, sizeof(fdvt_fd_confi_frame01_7sp));
  addr += ROUND_UP(fdvt_fd_confi_frame01_size, AIE_ALIGN);

  for (i = 0; i < MAX_ENQUE_FRAME_NUM; i++) {
    memcpy(addr, attr_fd_confi_frame01_7sp, sizeof(attr_fd_confi_frame01_7sp));
    addr += ROUND_UP(attr_fd_confi_frame01_size, AIE_ALIGN);
  }
}

static void fill_aie_fd_kernel_7sp(uint8_t* &addr) {
  memcpy(addr, fdvt_kernel_bias_loop00_0_frame01_7sp,
    sizeof(fdvt_kernel_bias_loop00_0_frame01_7sp));
  addr += ROUND_UP(fdvt_kernel_bias_loop00_0_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop00_1_frame01_7sp,
    sizeof(fdvt_kernel_bias_loop00_1_frame01_7sp));
  addr += ROUND_UP(fdvt_kernel_bias_loop00_1_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop01_0_frame01_7sp,
    sizeof(fdvt_kernel_bias_loop01_0_frame01_7sp));
  addr += ROUND_UP(fdvt_kernel_bias_loop01_0_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop01_1_frame01_7sp,
    sizeof(fdvt_kernel_bias_loop01_1_frame01_7sp));
  addr += ROUND_UP(fdvt_kernel_bias_loop01_1_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop02_0_frame01_7sp,
    sizeof(fdvt_kernel_bias_loop02_0_frame01_7sp));
  addr += ROUND_UP(fdvt_kernel_bias_loop02_0_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop02_1_frame01_7sp,
    sizeof(fdvt_kernel_bias_loop02_1_frame01_7sp));
  addr += ROUND_UP(fdvt_kernel_bias_loop02_1_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop03_0_frame01_7sp,
    sizeof(fdvt_kernel_bias_loop03_0_frame01_7sp));
  addr += ROUND_UP(fdvt_kernel_bias_loop03_0_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop03_1_frame01_7sp,
    sizeof(fdvt_kernel_bias_loop03_1_frame01_7sp));
  addr += ROUND_UP(fdvt_kernel_bias_loop03_1_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop04_0_frame01_7sp,
    sizeof(fdvt_kernel_bias_loop04_0_frame01_7sp));
  addr += ROUND_UP(fdvt_kernel_bias_loop04_0_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop04_1_frame01_7sp,
    sizeof(fdvt_kernel_bias_loop04_1_frame01_7sp));
  addr += ROUND_UP(fdvt_kernel_bias_loop04_1_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop05_0_frame01_7sp,
    sizeof(fdvt_kernel_bias_loop05_0_frame01_7sp));
  addr += ROUND_UP(fdvt_kernel_bias_loop05_0_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop05_1_frame01_7sp,
    sizeof(fdvt_kernel_bias_loop05_1_frame01_7sp));
  addr += ROUND_UP(fdvt_kernel_bias_loop05_1_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop06_0_frame01_7sp,
    sizeof(fdvt_kernel_bias_loop06_0_frame01_7sp));
  addr += ROUND_UP(fdvt_kernel_bias_loop06_0_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop06_1_frame01_7sp,
    sizeof(fdvt_kernel_bias_loop06_1_frame01_7sp));
  addr += ROUND_UP(fdvt_kernel_bias_loop06_1_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop07_0_frame01_7sp,
    sizeof(fdvt_kernel_bias_loop07_0_frame01_7sp));
  addr += ROUND_UP(fdvt_kernel_bias_loop07_0_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop07_1_frame01_7sp,
    sizeof(fdvt_kernel_bias_loop07_1_frame01_7sp));
  addr += ROUND_UP(fdvt_kernel_bias_loop07_1_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop08_0_frame01_7sp,
    sizeof(fdvt_kernel_bias_loop08_0_frame01_7sp));
  addr += ROUND_UP(fdvt_kernel_bias_loop08_0_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop08_1_frame01_7sp,
    sizeof(fdvt_kernel_bias_loop08_1_frame01_7sp));
  addr += ROUND_UP(fdvt_kernel_bias_loop08_1_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop09_0_frame01_7sp,
    sizeof(fdvt_kernel_bias_loop09_0_frame01_7sp));
  addr += ROUND_UP(fdvt_kernel_bias_loop09_0_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop09_1_frame01_7sp,
    sizeof(fdvt_kernel_bias_loop09_1_frame01_7sp));
  addr += ROUND_UP(fdvt_kernel_bias_loop09_1_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop10_0_frame01_7sp,
    sizeof(fdvt_kernel_bias_loop10_0_frame01_7sp));
  addr += ROUND_UP(fdvt_kernel_bias_loop10_0_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop10_1_frame01_7sp,
    sizeof(fdvt_kernel_bias_loop10_1_frame01_7sp));
  addr += ROUND_UP(fdvt_kernel_bias_loop10_1_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop11_0_frame01_7sp,
    sizeof(fdvt_kernel_bias_loop11_0_frame01_7sp));
  addr += ROUND_UP(fdvt_kernel_bias_loop11_0_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop11_1_frame01_7sp,
    sizeof(fdvt_kernel_bias_loop11_1_frame01_7sp));
  addr += ROUND_UP(fdvt_kernel_bias_loop11_1_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop12_0_frame01_7sp,
    sizeof(fdvt_kernel_bias_loop12_0_frame01_7sp));
  addr += ROUND_UP(fdvt_kernel_bias_loop12_0_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop12_1_frame01_7sp,
    sizeof(fdvt_kernel_bias_loop12_1_frame01_7sp));
  addr += ROUND_UP(fdvt_kernel_bias_loop12_1_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop13_0_frame01_7sp,
    sizeof(fdvt_kernel_bias_loop13_0_frame01_7sp));
  addr += ROUND_UP(fdvt_kernel_bias_loop13_0_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop13_1_frame01_7sp,
    sizeof(fdvt_kernel_bias_loop13_1_frame01_7sp));
  addr += ROUND_UP(fdvt_kernel_bias_loop13_1_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop14_0_frame01_7sp,
    sizeof(fdvt_kernel_bias_loop14_0_frame01_7sp));
  addr += ROUND_UP(fdvt_kernel_bias_loop14_0_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop14_1_frame01_7sp,
    sizeof(fdvt_kernel_bias_loop14_1_frame01_7sp));
  addr += ROUND_UP(fdvt_kernel_bias_loop14_1_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop15_0_frame01_7sp,
    sizeof(fdvt_kernel_bias_loop15_0_frame01_7sp));
  addr += ROUND_UP(fdvt_kernel_bias_loop15_0_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop15_1_frame01_7sp,
    sizeof(fdvt_kernel_bias_loop15_1_frame01_7sp));
  addr += ROUND_UP(fdvt_kernel_bias_loop15_1_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop16_0_frame01_7sp,
    sizeof(fdvt_kernel_bias_loop16_0_frame01_7sp));
  addr += ROUND_UP(fdvt_kernel_bias_loop16_0_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop16_1_frame01_7sp,
    sizeof(fdvt_kernel_bias_loop16_1_frame01_7sp));
  addr += ROUND_UP(fdvt_kernel_bias_loop16_1_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop17_0_frame01_7sp,
    sizeof(fdvt_kernel_bias_loop17_0_frame01_7sp));
  addr += ROUND_UP(fdvt_kernel_bias_loop17_0_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop17_1_frame01_7sp,
    sizeof(fdvt_kernel_bias_loop17_1_frame01_7sp));
  addr += ROUND_UP(fdvt_kernel_bias_loop17_1_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop18_0_frame01_7sp,
    sizeof(fdvt_kernel_bias_loop18_0_frame01_7sp));
  addr += ROUND_UP(fdvt_kernel_bias_loop18_0_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop18_1_frame01_7sp,
    sizeof(fdvt_kernel_bias_loop18_1_frame01_7sp));
  addr += ROUND_UP(fdvt_kernel_bias_loop18_1_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop19_0_frame01_7sp,
    sizeof(fdvt_kernel_bias_loop19_0_frame01_7sp));
  addr += ROUND_UP(fdvt_kernel_bias_loop19_0_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop19_1_frame01_7sp,
    sizeof(fdvt_kernel_bias_loop19_1_frame01_7sp));
  addr += ROUND_UP(fdvt_kernel_bias_loop19_1_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop20_0_frame01_7sp,
    sizeof(fdvt_kernel_bias_loop20_0_frame01_7sp));
  addr += ROUND_UP(fdvt_kernel_bias_loop20_0_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop20_1_frame01_7sp,
    sizeof(fdvt_kernel_bias_loop20_1_frame01_7sp));
  addr += ROUND_UP(fdvt_kernel_bias_loop20_1_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop21_0_frame01_7sp,
    sizeof(fdvt_kernel_bias_loop21_0_frame01_7sp));
  addr += ROUND_UP(fdvt_kernel_bias_loop21_0_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop21_1_frame01_7sp,
    sizeof(fdvt_kernel_bias_loop21_1_frame01_7sp));
  addr += ROUND_UP(fdvt_kernel_bias_loop21_1_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop22_0_frame01_7sp,
    sizeof(fdvt_kernel_bias_loop22_0_frame01_7sp));
  addr += ROUND_UP(fdvt_kernel_bias_loop22_0_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop22_1_frame01_7sp,
    sizeof(fdvt_kernel_bias_loop22_1_frame01_7sp));
  addr += ROUND_UP(fdvt_kernel_bias_loop22_1_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop23_0_frame01_7sp,
    sizeof(fdvt_kernel_bias_loop23_0_frame01_7sp));
  addr += ROUND_UP(fdvt_kernel_bias_loop23_0_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop23_1_frame01_7sp,
    sizeof(fdvt_kernel_bias_loop23_1_frame01_7sp));
  addr += ROUND_UP(fdvt_kernel_bias_loop23_1_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop24_0_frame01_7sp,
    sizeof(fdvt_kernel_bias_loop24_0_frame01_7sp));
  addr += ROUND_UP(fdvt_kernel_bias_loop24_0_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop24_1_frame01_7sp,
    sizeof(fdvt_kernel_bias_loop24_1_frame01_7sp));
  addr += ROUND_UP(fdvt_kernel_bias_loop24_1_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop25_0_frame01_7sp,
    sizeof(fdvt_kernel_bias_loop25_0_frame01_7sp));
  addr += ROUND_UP(fdvt_kernel_bias_loop25_0_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop25_1_frame01_7sp,
    sizeof(fdvt_kernel_bias_loop25_1_frame01_7sp));
  addr += ROUND_UP(fdvt_kernel_bias_loop25_1_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop26_0_frame01_7sp,
    sizeof(fdvt_kernel_bias_loop26_0_frame01_7sp));
  addr += ROUND_UP(fdvt_kernel_bias_loop26_0_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop26_1_frame01_7sp,
    sizeof(fdvt_kernel_bias_loop26_1_frame01_7sp));
  addr += ROUND_UP(fdvt_kernel_bias_loop26_1_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop27_0_frame01_7sp,
    sizeof(fdvt_kernel_bias_loop27_0_frame01_7sp));
  addr += ROUND_UP(fdvt_kernel_bias_loop27_0_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop27_1_frame01_7sp,
    sizeof(fdvt_kernel_bias_loop27_1_frame01_7sp));
  addr += ROUND_UP(fdvt_kernel_bias_loop27_1_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop29_0_frame01_7sp,
    sizeof(fdvt_kernel_bias_loop29_0_frame01_7sp));
  addr += ROUND_UP(fdvt_kernel_bias_loop29_0_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop29_1_frame01_7sp,
    sizeof(fdvt_kernel_bias_loop29_1_frame01_7sp));
  addr += ROUND_UP(fdvt_kernel_bias_loop29_1_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop30_0_frame01_7sp,
    sizeof(fdvt_kernel_bias_loop30_0_frame01_7sp));
  addr += ROUND_UP(fdvt_kernel_bias_loop30_0_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop30_1_frame01_7sp,
    sizeof(fdvt_kernel_bias_loop30_1_frame01_7sp));
  addr += ROUND_UP(fdvt_kernel_bias_loop30_1_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop31_0_frame01_7sp,
    sizeof(fdvt_kernel_bias_loop31_0_frame01_7sp));
  addr += ROUND_UP(fdvt_kernel_bias_loop31_0_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop31_1_frame01_7sp,
    sizeof(fdvt_kernel_bias_loop31_1_frame01_7sp));
  addr += ROUND_UP(fdvt_kernel_bias_loop31_1_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop32_0_frame01_7sp,
    sizeof(fdvt_kernel_bias_loop32_0_frame01_7sp));
  addr += ROUND_UP(fdvt_kernel_bias_loop32_0_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop32_1_frame01_7sp,
    sizeof(fdvt_kernel_bias_loop32_1_frame01_7sp));
  addr += ROUND_UP(fdvt_kernel_bias_loop32_1_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop33_0_frame01_7sp,
    sizeof(fdvt_kernel_bias_loop33_0_frame01_7sp));
  addr += ROUND_UP(fdvt_kernel_bias_loop33_0_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop33_1_frame01_7sp,
    sizeof(fdvt_kernel_bias_loop33_1_frame01_7sp));
  addr += ROUND_UP(fdvt_kernel_bias_loop33_1_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop34_0_frame01_7sp,
    sizeof(fdvt_kernel_bias_loop34_0_frame01_7sp));
  addr += ROUND_UP(fdvt_kernel_bias_loop34_0_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop34_1_frame01_7sp,
    sizeof(fdvt_kernel_bias_loop34_1_frame01_7sp));
  addr += ROUND_UP(fdvt_kernel_bias_loop34_1_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop35_0_frame01_7sp,
    sizeof(fdvt_kernel_bias_loop35_0_frame01_7sp));
  addr += ROUND_UP(fdvt_kernel_bias_loop35_0_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop35_1_frame01_7sp,
    sizeof(fdvt_kernel_bias_loop35_1_frame01_7sp));
  addr += ROUND_UP(fdvt_kernel_bias_loop35_1_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop36_0_frame01_7sp,
    sizeof(fdvt_kernel_bias_loop36_0_frame01_7sp));
  addr += ROUND_UP(fdvt_kernel_bias_loop36_0_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop36_1_frame01_7sp,
    sizeof(fdvt_kernel_bias_loop36_1_frame01_7sp));
  addr += ROUND_UP(fdvt_kernel_bias_loop36_1_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop37_0_frame01_7sp,
    sizeof(fdvt_kernel_bias_loop37_0_frame01_7sp));
  addr += ROUND_UP(fdvt_kernel_bias_loop37_0_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop37_1_frame01_7sp,
    sizeof(fdvt_kernel_bias_loop37_1_frame01_7sp));
  addr += ROUND_UP(fdvt_kernel_bias_loop37_1_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop38_0_frame01_7sp,
    sizeof(fdvt_kernel_bias_loop38_0_frame01_7sp));
  addr += ROUND_UP(fdvt_kernel_bias_loop38_0_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop38_1_frame01_7sp,
    sizeof(fdvt_kernel_bias_loop38_1_frame01_7sp));
  addr += ROUND_UP(fdvt_kernel_bias_loop38_1_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop39_0_frame01_7sp,
    sizeof(fdvt_kernel_bias_loop39_0_frame01_7sp));
  addr += ROUND_UP(fdvt_kernel_bias_loop39_0_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop39_1_frame01_7sp,
    sizeof(fdvt_kernel_bias_loop39_1_frame01_7sp));
  addr += ROUND_UP(fdvt_kernel_bias_loop39_1_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop40_0_frame01_7sp,
    sizeof(fdvt_kernel_bias_loop40_0_frame01_7sp));
  addr += ROUND_UP(fdvt_kernel_bias_loop40_0_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop40_1_frame01_7sp,
    sizeof(fdvt_kernel_bias_loop40_1_frame01_7sp));
  addr += ROUND_UP(fdvt_kernel_bias_loop40_1_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop41_0_frame01_7sp,
    sizeof(fdvt_kernel_bias_loop41_0_frame01_7sp));
  addr += ROUND_UP(fdvt_kernel_bias_loop41_0_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop41_1_frame01_7sp,
    sizeof(fdvt_kernel_bias_loop41_1_frame01_7sp));
  addr += ROUND_UP(fdvt_kernel_bias_loop41_1_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop42_0_frame01_7sp,
    sizeof(fdvt_kernel_bias_loop42_0_frame01_7sp));
  addr += ROUND_UP(fdvt_kernel_bias_loop42_0_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop42_1_frame01_7sp,
    sizeof(fdvt_kernel_bias_loop42_1_frame01_7sp));
  addr += ROUND_UP(fdvt_kernel_bias_loop42_1_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop43_0_frame01_7sp,
    sizeof(fdvt_kernel_bias_loop43_0_frame01_7sp));
  addr += ROUND_UP(fdvt_kernel_bias_loop43_0_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop43_1_frame01_7sp,
    sizeof(fdvt_kernel_bias_loop43_1_frame01_7sp));
  addr += ROUND_UP(fdvt_kernel_bias_loop43_1_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop44_0_frame01_7sp,
    sizeof(fdvt_kernel_bias_loop44_0_frame01_7sp));
  addr += ROUND_UP(fdvt_kernel_bias_loop44_0_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop44_1_frame01_7sp,
    sizeof(fdvt_kernel_bias_loop44_1_frame01_7sp));
  addr += ROUND_UP(fdvt_kernel_bias_loop44_1_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop45_0_frame01_7sp,
    sizeof(fdvt_kernel_bias_loop45_0_frame01_7sp));
  addr += ROUND_UP(fdvt_kernel_bias_loop45_0_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop45_1_frame01_7sp,
    sizeof(fdvt_kernel_bias_loop45_1_frame01_7sp));
  addr += ROUND_UP(fdvt_kernel_bias_loop45_1_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop46_0_frame01_7sp,
    sizeof(fdvt_kernel_bias_loop46_0_frame01_7sp));
  addr += ROUND_UP(fdvt_kernel_bias_loop46_0_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop46_1_frame01_7sp,
    sizeof(fdvt_kernel_bias_loop46_1_frame01_7sp));
  addr += ROUND_UP(fdvt_kernel_bias_loop46_1_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop47_0_frame01_7sp,
    sizeof(fdvt_kernel_bias_loop47_0_frame01_7sp));
  addr += ROUND_UP(fdvt_kernel_bias_loop47_0_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop47_1_frame01_7sp,
    sizeof(fdvt_kernel_bias_loop47_1_frame01_7sp));
  addr += ROUND_UP(fdvt_kernel_bias_loop47_1_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop48_0_frame01_7sp,
    sizeof(fdvt_kernel_bias_loop48_0_frame01_7sp));
  addr += ROUND_UP(fdvt_kernel_bias_loop48_0_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop48_1_frame01_7sp,
    sizeof(fdvt_kernel_bias_loop48_1_frame01_7sp));
  addr += ROUND_UP(fdvt_kernel_bias_loop48_1_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop49_0_frame01_7sp,
    sizeof(fdvt_kernel_bias_loop49_0_frame01_7sp));
  addr += ROUND_UP(fdvt_kernel_bias_loop49_0_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop49_1_frame01_7sp,
    sizeof(fdvt_kernel_bias_loop49_1_frame01_7sp));
  addr += ROUND_UP(fdvt_kernel_bias_loop49_1_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop50_0_frame01_7sp,
    sizeof(fdvt_kernel_bias_loop50_0_frame01_7sp));
  addr += ROUND_UP(fdvt_kernel_bias_loop50_0_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop50_1_frame01_7sp,
    sizeof(fdvt_kernel_bias_loop50_1_frame01_7sp));
  addr += ROUND_UP(fdvt_kernel_bias_loop50_1_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop51_0_frame01_7sp,
    sizeof(fdvt_kernel_bias_loop51_0_frame01_7sp));
  addr += ROUND_UP(fdvt_kernel_bias_loop51_0_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop51_1_frame01_7sp,
    sizeof(fdvt_kernel_bias_loop51_1_frame01_7sp));
  addr += ROUND_UP(fdvt_kernel_bias_loop51_1_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop52_0_frame01_7sp,
    sizeof(fdvt_kernel_bias_loop52_0_frame01_7sp));
  addr += ROUND_UP(fdvt_kernel_bias_loop52_0_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop52_1_frame01_7sp,
    sizeof(fdvt_kernel_bias_loop52_1_frame01_7sp));
  addr += ROUND_UP(fdvt_kernel_bias_loop52_1_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop53_0_frame01_7sp,
    sizeof(fdvt_kernel_bias_loop53_0_frame01_7sp));
  addr += ROUND_UP(fdvt_kernel_bias_loop53_0_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop53_1_frame01_7sp,
    sizeof(fdvt_kernel_bias_loop53_1_frame01_7sp));
  addr += ROUND_UP(fdvt_kernel_bias_loop53_1_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop54_0_frame01_7sp,
    sizeof(fdvt_kernel_bias_loop54_0_frame01_7sp));
  addr += ROUND_UP(fdvt_kernel_bias_loop54_0_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop54_1_frame01_7sp,
    sizeof(fdvt_kernel_bias_loop54_1_frame01_7sp));
  addr += ROUND_UP(fdvt_kernel_bias_loop54_1_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop55_0_frame01_7sp,
    sizeof(fdvt_kernel_bias_loop55_0_frame01_7sp));
  addr += ROUND_UP(fdvt_kernel_bias_loop55_0_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop55_1_frame01_7sp,
    sizeof(fdvt_kernel_bias_loop55_1_frame01_7sp));
  addr += ROUND_UP(fdvt_kernel_bias_loop55_1_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop56_0_frame01_7sp,
    sizeof(fdvt_kernel_bias_loop56_0_frame01_7sp));
  addr += ROUND_UP(fdvt_kernel_bias_loop56_0_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop56_1_frame01_7sp,
    sizeof(fdvt_kernel_bias_loop56_1_frame01_7sp));
  addr += ROUND_UP(fdvt_kernel_bias_loop56_1_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop58_0_frame01_7sp,
    sizeof(fdvt_kernel_bias_loop58_0_frame01_7sp));
  addr += ROUND_UP(fdvt_kernel_bias_loop58_0_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop58_1_frame01_7sp,
    sizeof(fdvt_kernel_bias_loop58_1_frame01_7sp));
  addr += ROUND_UP(fdvt_kernel_bias_loop58_1_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop59_0_frame01_7sp,
    sizeof(fdvt_kernel_bias_loop59_0_frame01_7sp));
  addr += ROUND_UP(fdvt_kernel_bias_loop59_0_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop59_1_frame01_7sp,
    sizeof(fdvt_kernel_bias_loop59_1_frame01_7sp));
  addr += ROUND_UP(fdvt_kernel_bias_loop59_1_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop60_0_frame01_7sp,
    sizeof(fdvt_kernel_bias_loop60_0_frame01_7sp));
  addr += ROUND_UP(fdvt_kernel_bias_loop60_0_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop60_1_frame01_7sp,
    sizeof(fdvt_kernel_bias_loop60_1_frame01_7sp));
  addr += ROUND_UP(fdvt_kernel_bias_loop60_1_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop61_0_frame01_7sp,
    sizeof(fdvt_kernel_bias_loop61_0_frame01_7sp));
  addr += ROUND_UP(fdvt_kernel_bias_loop61_0_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop61_1_frame01_7sp,
    sizeof(fdvt_kernel_bias_loop61_1_frame01_7sp));
  addr += ROUND_UP(fdvt_kernel_bias_loop61_1_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop62_0_frame01_7sp,
    sizeof(fdvt_kernel_bias_loop62_0_frame01_7sp));
  addr += ROUND_UP(fdvt_kernel_bias_loop62_0_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop62_1_frame01_7sp,
    sizeof(fdvt_kernel_bias_loop62_1_frame01_7sp));
  addr += ROUND_UP(fdvt_kernel_bias_loop62_1_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop63_0_frame01_7sp,
    sizeof(fdvt_kernel_bias_loop63_0_frame01_7sp));
  addr += ROUND_UP(fdvt_kernel_bias_loop63_0_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop63_1_frame01_7sp,
    sizeof(fdvt_kernel_bias_loop63_1_frame01_7sp));
  addr += ROUND_UP(fdvt_kernel_bias_loop63_1_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop64_0_frame01_7sp,
    sizeof(fdvt_kernel_bias_loop64_0_frame01_7sp));
  addr += ROUND_UP(fdvt_kernel_bias_loop64_0_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop64_1_frame01_7sp,
    sizeof(fdvt_kernel_bias_loop64_1_frame01_7sp));
  addr += ROUND_UP(fdvt_kernel_bias_loop64_1_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop65_0_frame01_7sp,
    sizeof(fdvt_kernel_bias_loop65_0_frame01_7sp));
  addr += ROUND_UP(fdvt_kernel_bias_loop65_0_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop65_1_frame01_7sp,
    sizeof(fdvt_kernel_bias_loop65_1_frame01_7sp));
  addr += ROUND_UP(fdvt_kernel_bias_loop65_1_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop66_0_frame01_7sp,
    sizeof(fdvt_kernel_bias_loop66_0_frame01_7sp));
  addr += ROUND_UP(fdvt_kernel_bias_loop66_0_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop66_1_frame01_7sp,
    sizeof(fdvt_kernel_bias_loop66_1_frame01_7sp));
  addr += ROUND_UP(fdvt_kernel_bias_loop66_1_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop67_0_frame01_7sp,
    sizeof(fdvt_kernel_bias_loop67_0_frame01_7sp));
  addr += ROUND_UP(fdvt_kernel_bias_loop67_0_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop67_1_frame01_7sp,
    sizeof(fdvt_kernel_bias_loop67_1_frame01_7sp));
  addr += ROUND_UP(fdvt_kernel_bias_loop67_1_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop68_0_frame01_7sp,
    sizeof(fdvt_kernel_bias_loop68_0_frame01_7sp));
  addr += ROUND_UP(fdvt_kernel_bias_loop68_0_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop68_1_frame01_7sp,
    sizeof(fdvt_kernel_bias_loop68_1_frame01_7sp));
  addr += ROUND_UP(fdvt_kernel_bias_loop68_1_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop69_0_frame01_7sp,
    sizeof(fdvt_kernel_bias_loop69_0_frame01_7sp));
  addr += ROUND_UP(fdvt_kernel_bias_loop69_0_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop69_1_frame01_7sp,
    sizeof(fdvt_kernel_bias_loop69_1_frame01_7sp));
  addr += ROUND_UP(fdvt_kernel_bias_loop69_1_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop70_0_frame01_7sp,
    sizeof(fdvt_kernel_bias_loop70_0_frame01_7sp));
  addr += ROUND_UP(fdvt_kernel_bias_loop70_0_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop70_1_frame01_7sp,
    sizeof(fdvt_kernel_bias_loop70_1_frame01_7sp));
  addr += ROUND_UP(fdvt_kernel_bias_loop70_1_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop71_0_frame01_7sp,
    sizeof(fdvt_kernel_bias_loop71_0_frame01_7sp));
  addr += ROUND_UP(fdvt_kernel_bias_loop71_0_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop71_1_frame01_7sp,
    sizeof(fdvt_kernel_bias_loop71_1_frame01_7sp));
  addr += ROUND_UP(fdvt_kernel_bias_loop71_1_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop72_0_frame01_7sp,
    sizeof(fdvt_kernel_bias_loop72_0_frame01_7sp));
  addr += ROUND_UP(fdvt_kernel_bias_loop72_0_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop72_1_frame01_7sp,
    sizeof(fdvt_kernel_bias_loop72_1_frame01_7sp));
  addr += ROUND_UP(fdvt_kernel_bias_loop72_1_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop73_0_frame01_7sp,
    sizeof(fdvt_kernel_bias_loop73_0_frame01_7sp));
  addr += ROUND_UP(fdvt_kernel_bias_loop73_0_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop73_1_frame01_7sp,
    sizeof(fdvt_kernel_bias_loop73_1_frame01_7sp));
  addr += ROUND_UP(fdvt_kernel_bias_loop73_1_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop74_0_frame01_7sp,
    sizeof(fdvt_kernel_bias_loop74_0_frame01_7sp));
  addr += ROUND_UP(fdvt_kernel_bias_loop74_0_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop74_1_frame01_7sp,
    sizeof(fdvt_kernel_bias_loop74_1_frame01_7sp));
  addr += ROUND_UP(fdvt_kernel_bias_loop74_1_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop75_0_frame01_7sp,
    sizeof(fdvt_kernel_bias_loop75_0_frame01_7sp));
  addr += ROUND_UP(fdvt_kernel_bias_loop75_0_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop75_1_frame01_7sp,
    sizeof(fdvt_kernel_bias_loop75_1_frame01_7sp));
  addr += ROUND_UP(fdvt_kernel_bias_loop75_1_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop76_0_frame01_7sp,
    sizeof(fdvt_kernel_bias_loop76_0_frame01_7sp));
  addr += ROUND_UP(fdvt_kernel_bias_loop76_0_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop76_1_frame01_7sp,
    sizeof(fdvt_kernel_bias_loop76_1_frame01_7sp));
  addr += ROUND_UP(fdvt_kernel_bias_loop76_1_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop77_0_frame01_7sp,
    sizeof(fdvt_kernel_bias_loop77_0_frame01_7sp));
  addr += ROUND_UP(fdvt_kernel_bias_loop77_0_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop77_1_frame01_7sp,
    sizeof(fdvt_kernel_bias_loop77_1_frame01_7sp));
  addr += ROUND_UP(fdvt_kernel_bias_loop77_1_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop78_0_frame01_7sp,
    sizeof(fdvt_kernel_bias_loop78_0_frame01_7sp));
  addr += ROUND_UP(fdvt_kernel_bias_loop78_0_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop78_1_frame01_7sp,
    sizeof(fdvt_kernel_bias_loop78_1_frame01_7sp));
  addr += ROUND_UP(fdvt_kernel_bias_loop78_1_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop79_0_frame01_7sp,
    sizeof(fdvt_kernel_bias_loop79_0_frame01_7sp));
  addr += ROUND_UP(fdvt_kernel_bias_loop79_0_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop79_1_frame01_7sp,
    sizeof(fdvt_kernel_bias_loop79_1_frame01_7sp));
  addr += ROUND_UP(fdvt_kernel_bias_loop79_1_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop80_0_frame01_7sp,
    sizeof(fdvt_kernel_bias_loop80_0_frame01_7sp));
  addr += ROUND_UP(fdvt_kernel_bias_loop80_0_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop80_1_frame01_7sp,
    sizeof(fdvt_kernel_bias_loop80_1_frame01_7sp));
  addr += ROUND_UP(fdvt_kernel_bias_loop80_1_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop81_0_frame01_7sp,
    sizeof(fdvt_kernel_bias_loop81_0_frame01_7sp));
  addr += ROUND_UP(fdvt_kernel_bias_loop81_0_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop81_1_frame01_7sp,
    sizeof(fdvt_kernel_bias_loop81_1_frame01_7sp));
  addr += ROUND_UP(fdvt_kernel_bias_loop81_1_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop82_0_frame01_7sp,
    sizeof(fdvt_kernel_bias_loop82_0_frame01_7sp));
  addr += ROUND_UP(fdvt_kernel_bias_loop82_0_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop82_1_frame01_7sp,
    sizeof(fdvt_kernel_bias_loop82_1_frame01_7sp));
  addr += ROUND_UP(fdvt_kernel_bias_loop82_1_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop83_0_frame01_7sp,
    sizeof(fdvt_kernel_bias_loop83_0_frame01_7sp));
  addr += ROUND_UP(fdvt_kernel_bias_loop83_0_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop83_1_frame01_7sp,
    sizeof(fdvt_kernel_bias_loop83_1_frame01_7sp));
  addr += ROUND_UP(fdvt_kernel_bias_loop83_1_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop84_0_frame01_7sp,
    sizeof(fdvt_kernel_bias_loop84_0_frame01_7sp));
  addr += ROUND_UP(fdvt_kernel_bias_loop84_0_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop84_1_frame01_7sp,
    sizeof(fdvt_kernel_bias_loop84_1_frame01_7sp));
  addr += ROUND_UP(fdvt_kernel_bias_loop84_1_frame01_size, AIE_ALIGN);
}

static void fill_aie_attr_kernel_7sp(uint8_t* &addr) {
  memcpy(addr, gender_kernel_bias_loop00_0_frame01_7sp,
    sizeof(gender_kernel_bias_loop00_0_frame01_7sp));
  addr += ROUND_UP(gender_kernel_bias_loop00_0_frame01_size, AIE_ALIGN);

  memcpy(addr, gender_kernel_bias_loop00_1_frame01_7sp,
    sizeof(gender_kernel_bias_loop00_1_frame01_7sp));
  addr += ROUND_UP(gender_kernel_bias_loop00_1_frame01_size, AIE_ALIGN);

  memcpy(addr, gender_kernel_bias_loop01_0_frame01_7sp,
    sizeof(gender_kernel_bias_loop01_0_frame01_7sp));
  addr += ROUND_UP(gender_kernel_bias_loop01_0_frame01_size, AIE_ALIGN);

  memcpy(addr, gender_kernel_bias_loop01_1_frame01_7sp,
    sizeof(gender_kernel_bias_loop01_1_frame01_7sp));
  addr += ROUND_UP(gender_kernel_bias_loop01_1_frame01_size, AIE_ALIGN);

  memcpy(addr, gender_kernel_bias_loop02_0_frame01_7sp,
    sizeof(gender_kernel_bias_loop02_0_frame01_7sp));
  addr += ROUND_UP(gender_kernel_bias_loop02_0_frame01_size, AIE_ALIGN);

  memcpy(addr, gender_kernel_bias_loop02_1_frame01_7sp,
    sizeof(gender_kernel_bias_loop02_1_frame01_7sp));
  addr += ROUND_UP(gender_kernel_bias_loop02_1_frame01_size, AIE_ALIGN);

  memcpy(addr, gender_kernel_bias_loop03_0_frame01_7sp,
    sizeof(gender_kernel_bias_loop03_0_frame01_7sp));
  addr += ROUND_UP(gender_kernel_bias_loop03_0_frame01_size, AIE_ALIGN);

  memcpy(addr, gender_kernel_bias_loop03_1_frame01_7sp,
    sizeof(gender_kernel_bias_loop03_1_frame01_7sp));
  addr += ROUND_UP(gender_kernel_bias_loop03_1_frame01_size, AIE_ALIGN);

  memcpy(addr, gender_kernel_bias_loop04_0_frame01_7sp,
    sizeof(gender_kernel_bias_loop04_0_frame01_7sp));
  addr += ROUND_UP(gender_kernel_bias_loop04_0_frame01_size, AIE_ALIGN);

  memcpy(addr, gender_kernel_bias_loop04_1_frame01_7sp,
    sizeof(gender_kernel_bias_loop04_1_frame01_7sp));
  addr += ROUND_UP(gender_kernel_bias_loop04_1_frame01_size, AIE_ALIGN);

  memcpy(addr, gender_kernel_bias_loop05_0_frame01_7sp,
    sizeof(gender_kernel_bias_loop05_0_frame01_7sp));
  addr += ROUND_UP(gender_kernel_bias_loop05_0_frame01_size, AIE_ALIGN);

  memcpy(addr, gender_kernel_bias_loop05_1_frame01_7sp,
    sizeof(gender_kernel_bias_loop05_1_frame01_7sp));
  addr += ROUND_UP(gender_kernel_bias_loop05_1_frame01_size, AIE_ALIGN);

  memcpy(addr, gender_kernel_bias_loop06_0_frame01_7sp,
    sizeof(gender_kernel_bias_loop06_0_frame01_7sp));
  addr += ROUND_UP(gender_kernel_bias_loop06_0_frame01_size, AIE_ALIGN);

  memcpy(addr, gender_kernel_bias_loop06_1_frame01_7sp,
    sizeof(gender_kernel_bias_loop06_1_frame01_7sp));
  addr += ROUND_UP(gender_kernel_bias_loop06_1_frame01_size, AIE_ALIGN);

  memcpy(addr, gender_kernel_bias_loop07_0_frame01_7sp,
    sizeof(gender_kernel_bias_loop07_0_frame01_7sp));
  addr += ROUND_UP(gender_kernel_bias_loop07_0_frame01_size, AIE_ALIGN);

  memcpy(addr, gender_kernel_bias_loop07_1_frame01_7sp,
    sizeof(gender_kernel_bias_loop07_1_frame01_7sp));
  addr += ROUND_UP(gender_kernel_bias_loop07_1_frame01_size, AIE_ALIGN);

  memcpy(addr, gender_kernel_bias_loop08_0_frame01_7sp,
    sizeof(gender_kernel_bias_loop08_0_frame01_7sp));
  addr += ROUND_UP(gender_kernel_bias_loop08_0_frame01_size, AIE_ALIGN);

  memcpy(addr, gender_kernel_bias_loop08_1_frame01_7sp,
    sizeof(gender_kernel_bias_loop08_1_frame01_7sp));
  addr += ROUND_UP(gender_kernel_bias_loop08_1_frame01_size, AIE_ALIGN);

  memcpy(addr, gender_kernel_bias_loop09_0_frame01_7sp,
    sizeof(gender_kernel_bias_loop09_0_frame01_7sp));
  addr += ROUND_UP(gender_kernel_bias_loop09_0_frame01_size, AIE_ALIGN);

  memcpy(addr, gender_kernel_bias_loop09_1_frame01_7sp,
    sizeof(gender_kernel_bias_loop09_1_frame01_7sp));
  addr += ROUND_UP(gender_kernel_bias_loop09_1_frame01_size, AIE_ALIGN);

  memcpy(addr, gender_kernel_bias_loop10_0_frame01_7sp,
    sizeof(gender_kernel_bias_loop10_0_frame01_7sp));
  addr += ROUND_UP(gender_kernel_bias_loop10_0_frame01_size, AIE_ALIGN);

  memcpy(addr, gender_kernel_bias_loop10_1_frame01_7sp,
    sizeof(gender_kernel_bias_loop10_1_frame01_7sp));
  addr += ROUND_UP(gender_kernel_bias_loop10_1_frame01_size, AIE_ALIGN);

  memcpy(addr, gender_kernel_bias_loop11_0_frame01_7sp,
    sizeof(gender_kernel_bias_loop11_0_frame01_7sp));
  addr += ROUND_UP(gender_kernel_bias_loop11_0_frame01_size, AIE_ALIGN);

  memcpy(addr, gender_kernel_bias_loop11_1_frame01_7sp,
    sizeof(gender_kernel_bias_loop11_1_frame01_7sp));
  addr += ROUND_UP(gender_kernel_bias_loop11_1_frame01_size, AIE_ALIGN);

  memcpy(addr, gender_kernel_bias_loop12_0_frame01_7sp,
    sizeof(gender_kernel_bias_loop12_0_frame01_7sp));
  addr += ROUND_UP(gender_kernel_bias_loop12_0_frame01_size, AIE_ALIGN);

  memcpy(addr, gender_kernel_bias_loop12_1_frame01_7sp,
    sizeof(gender_kernel_bias_loop12_1_frame01_7sp));
  addr += ROUND_UP(gender_kernel_bias_loop12_1_frame01_size, AIE_ALIGN);

  memcpy(addr, gender_kernel_bias_loop13_0_frame01_7sp,
    sizeof(gender_kernel_bias_loop13_0_frame01_7sp));
  addr += ROUND_UP(gender_kernel_bias_loop13_0_frame01_size, AIE_ALIGN);

  memcpy(addr, gender_kernel_bias_loop13_1_frame01_7sp,
    sizeof(gender_kernel_bias_loop13_1_frame01_7sp));
  addr += ROUND_UP(gender_kernel_bias_loop13_1_frame01_size, AIE_ALIGN);

  memcpy(addr, gender_kernel_bias_loop14_0_frame01_7sp,
    sizeof(gender_kernel_bias_loop14_0_frame01_7sp));
  addr += ROUND_UP(gender_kernel_bias_loop14_0_frame01_size, AIE_ALIGN);

  memcpy(addr, gender_kernel_bias_loop14_1_frame01_7sp,
    sizeof(gender_kernel_bias_loop14_1_frame01_7sp));
  addr += ROUND_UP(gender_kernel_bias_loop14_1_frame01_size, AIE_ALIGN);

  memcpy(addr, gender_kernel_bias_loop15_0_frame01_7sp,
    sizeof(gender_kernel_bias_loop15_0_frame01_7sp));
  addr += ROUND_UP(gender_kernel_bias_loop15_0_frame01_size, AIE_ALIGN);

  memcpy(addr, gender_kernel_bias_loop15_1_frame01_7sp,
    sizeof(gender_kernel_bias_loop15_1_frame01_7sp));
  addr += ROUND_UP(gender_kernel_bias_loop15_1_frame01_size, AIE_ALIGN);

  memcpy(addr, gender_kernel_bias_loop16_0_frame01_7sp,
    sizeof(gender_kernel_bias_loop16_0_frame01_7sp));
  addr += ROUND_UP(gender_kernel_bias_loop16_0_frame01_size, AIE_ALIGN);

  memcpy(addr, gender_kernel_bias_loop16_1_frame01_7sp,
    sizeof(gender_kernel_bias_loop16_1_frame01_7sp));
  addr += ROUND_UP(gender_kernel_bias_loop16_1_frame01_size, AIE_ALIGN);

  memcpy(addr, gender_kernel_bias_loop17_0_frame01_7sp,
    sizeof(gender_kernel_bias_loop17_0_frame01_7sp));
  addr += ROUND_UP(gender_kernel_bias_loop17_0_frame01_size, AIE_ALIGN);

  memcpy(addr, gender_kernel_bias_loop17_1_frame01_7sp,
    sizeof(gender_kernel_bias_loop17_1_frame01_7sp));
  addr += ROUND_UP(gender_kernel_bias_loop17_1_frame01_size, AIE_ALIGN);

  memcpy(addr, gender_kernel_bias_loop18_0_frame01_7sp,
    sizeof(gender_kernel_bias_loop18_0_frame01_7sp));
  addr += ROUND_UP(gender_kernel_bias_loop18_0_frame01_size, AIE_ALIGN);

  memcpy(addr, gender_kernel_bias_loop18_1_frame01_7sp,
    sizeof(gender_kernel_bias_loop18_1_frame01_7sp));
  addr += ROUND_UP(gender_kernel_bias_loop18_1_frame01_size, AIE_ALIGN);

  memcpy(addr, gender_kernel_bias_loop19_0_frame01_7sp,
    sizeof(gender_kernel_bias_loop19_0_frame01_7sp));
  addr += ROUND_UP(gender_kernel_bias_loop19_0_frame01_size, AIE_ALIGN);

  memcpy(addr, gender_kernel_bias_loop19_1_frame01_7sp,
    sizeof(gender_kernel_bias_loop19_1_frame01_7sp));
  addr += ROUND_UP(gender_kernel_bias_loop19_1_frame01_size, AIE_ALIGN);

  memcpy(addr, gender_kernel_bias_loop20_0_frame01_7sp,
    sizeof(gender_kernel_bias_loop20_0_frame01_7sp));
  addr += ROUND_UP(gender_kernel_bias_loop20_0_frame01_size, AIE_ALIGN);

  memcpy(addr, gender_kernel_bias_loop20_1_frame01_7sp,
    sizeof(gender_kernel_bias_loop20_1_frame01_7sp));
  addr += ROUND_UP(gender_kernel_bias_loop20_1_frame01_size, AIE_ALIGN);

  memcpy(addr, gender_kernel_bias_loop21_0_frame01_7sp,
    sizeof(gender_kernel_bias_loop21_0_frame01_7sp));
  addr += ROUND_UP(gender_kernel_bias_loop21_0_frame01_size, AIE_ALIGN);

  memcpy(addr, gender_kernel_bias_loop21_1_frame01_7sp,
    sizeof(gender_kernel_bias_loop21_1_frame01_7sp));
  addr += ROUND_UP(gender_kernel_bias_loop21_1_frame01_size, AIE_ALIGN);

  memcpy(addr, gender_kernel_bias_loop22_0_frame01_7sp,
    sizeof(gender_kernel_bias_loop22_0_frame01_7sp));
  addr += ROUND_UP(gender_kernel_bias_loop22_0_frame01_size, AIE_ALIGN);

  memcpy(addr, gender_kernel_bias_loop22_1_frame01_7sp,
    sizeof(gender_kernel_bias_loop22_1_frame01_7sp));
  addr += ROUND_UP(gender_kernel_bias_loop22_1_frame01_size, AIE_ALIGN);

  memcpy(addr, gender_kernel_bias_loop23_0_frame01_7sp,
    sizeof(gender_kernel_bias_loop23_0_frame01_7sp));
  addr += ROUND_UP(gender_kernel_bias_loop23_0_frame01_size, AIE_ALIGN);

  memcpy(addr, gender_kernel_bias_loop23_1_frame01_7sp,
    sizeof(gender_kernel_bias_loop23_1_frame01_7sp));
  addr += ROUND_UP(gender_kernel_bias_loop23_1_frame01_size, AIE_ALIGN);

  memcpy(addr, gender_kernel_bias_loop24_0_frame01_7sp,
    sizeof(gender_kernel_bias_loop24_0_frame01_7sp));
  addr += ROUND_UP(gender_kernel_bias_loop24_0_frame01_size, AIE_ALIGN);

  memcpy(addr, gender_kernel_bias_loop24_1_frame01_7sp,
    sizeof(gender_kernel_bias_loop24_1_frame01_7sp));
  addr += ROUND_UP(gender_kernel_bias_loop24_1_frame01_size, AIE_ALIGN);

  memcpy(addr, gender_kernel_bias_loop25_0_frame01_7sp,
    sizeof(gender_kernel_bias_loop25_0_frame01_7sp));
  addr += ROUND_UP(gender_kernel_bias_loop25_0_frame01_size, AIE_ALIGN);

  memcpy(addr, gender_kernel_bias_loop25_1_frame01_7sp,
    sizeof(gender_kernel_bias_loop25_1_frame01_7sp));
  addr += ROUND_UP(gender_kernel_bias_loop25_1_frame01_size, AIE_ALIGN);
}

static void fill_aie_fldmodel_7sp(uint8_t* &addr) {
  /* fld blink weight forest model */
  memcpy(addr, fdvt_fld_blink_weight_forest14_7sp,
    sizeof(fdvt_fld_blink_weight_forest14_7sp));
  addr += ROUND_UP(fdvt_fld_blink_weight_forest14_size, AIE_ALIGN);

  /* fld fp forest model */
  memcpy(addr, fdvt_fld_fp_forest00_om45_7sp,
    sizeof(fdvt_fld_fp_forest00_om45_7sp));
  addr += ROUND_UP(fdvt_fld_fp_forest00_om45_size, AIE_ALIGN);

  memcpy(addr, fdvt_fld_fp_forest01_om45_7sp,
    sizeof(fdvt_fld_fp_forest01_om45_7sp));
  addr += ROUND_UP(fdvt_fld_fp_forest01_om45_size, AIE_ALIGN);

  memcpy(addr, fdvt_fld_fp_forest02_om45_7sp,
    sizeof(fdvt_fld_fp_forest02_om45_7sp));
  addr += ROUND_UP(fdvt_fld_fp_forest02_om45_size, AIE_ALIGN);

  memcpy(addr, fdvt_fld_fp_forest03_om45_7sp,
    sizeof(fdvt_fld_fp_forest03_om45_7sp));
  addr += ROUND_UP(fdvt_fld_fp_forest03_om45_size, AIE_ALIGN);

  memcpy(addr, fdvt_fld_fp_forest04_om45_7sp,
    sizeof(fdvt_fld_fp_forest04_om45_7sp));
  addr += ROUND_UP(fdvt_fld_fp_forest04_om45_size, AIE_ALIGN);

  memcpy(addr, fdvt_fld_fp_forest05_om45_7sp,
    sizeof(fdvt_fld_fp_forest05_om45_7sp));
  addr += ROUND_UP(fdvt_fld_fp_forest05_om45_size, AIE_ALIGN);

  memcpy(addr, fdvt_fld_fp_forest06_om45_7sp,
    sizeof(fdvt_fld_fp_forest06_om45_7sp));
  addr += ROUND_UP(fdvt_fld_fp_forest06_om45_size, AIE_ALIGN);

  memcpy(addr, fdvt_fld_fp_forest07_om45_7sp,
    sizeof(fdvt_fld_fp_forest07_om45_7sp));
  addr += ROUND_UP(fdvt_fld_fp_forest07_om45_size, AIE_ALIGN);

  memcpy(addr, fdvt_fld_fp_forest08_om45_7sp,
    sizeof(fdvt_fld_fp_forest08_om45_7sp));
  addr += ROUND_UP(fdvt_fld_fp_forest08_om45_size, AIE_ALIGN);

  memcpy(addr, fdvt_fld_fp_forest09_om45_7sp,
    sizeof(fdvt_fld_fp_forest09_om45_7sp));
  addr += ROUND_UP(fdvt_fld_fp_forest09_om45_size, AIE_ALIGN);

  memcpy(addr, fdvt_fld_fp_forest10_om45_7sp,
    sizeof(fdvt_fld_fp_forest10_om45_7sp));
  addr += ROUND_UP(fdvt_fld_fp_forest10_om45_size, AIE_ALIGN);

  memcpy(addr, fdvt_fld_fp_forest11_om45_7sp,
    sizeof(fdvt_fld_fp_forest11_om45_7sp));
  addr += ROUND_UP(fdvt_fld_fp_forest11_om45_size, AIE_ALIGN);

  memcpy(addr, fdvt_fld_fp_forest12_om45_7sp,
    sizeof(fdvt_fld_fp_forest12_om45_7sp));
  addr += ROUND_UP(fdvt_fld_fp_forest12_om45_size, AIE_ALIGN);

  memcpy(addr, fdvt_fld_fp_forest13_om45_7sp,
    sizeof(fdvt_fld_fp_forest13_om45_7sp));
  addr += ROUND_UP(fdvt_fld_fp_forest13_om45_size, AIE_ALIGN);

  memcpy(addr, fdvt_fld_fp_forest14_om45_7sp,
    sizeof(fdvt_fld_fp_forest14_om45_7sp));
  addr += ROUND_UP(fdvt_fld_fp_forest14_om45_size, AIE_ALIGN);

  /* fld leafnode forest model */
  memcpy(addr, fdvt_fld_leafnode_forest00_7sp,
    sizeof(fdvt_fld_leafnode_forest00_7sp));
  addr += ROUND_UP(fdvt_fld_leafnode_forest00_size, AIE_ALIGN);

  memcpy(addr, fdvt_fld_leafnode_forest01_7sp,
    sizeof(fdvt_fld_leafnode_forest01_7sp));
  addr += ROUND_UP(fdvt_fld_leafnode_forest01_size, AIE_ALIGN);

  memcpy(addr, fdvt_fld_leafnode_forest02_7sp,
    sizeof(fdvt_fld_leafnode_forest02_7sp));
  addr += ROUND_UP(fdvt_fld_leafnode_forest02_size, AIE_ALIGN);

  memcpy(addr, fdvt_fld_leafnode_forest03_7sp,
    sizeof(fdvt_fld_leafnode_forest03_7sp));
  addr += ROUND_UP(fdvt_fld_leafnode_forest03_size, AIE_ALIGN);

  memcpy(addr, fdvt_fld_leafnode_forest04_7sp,
    sizeof(fdvt_fld_leafnode_forest04_7sp));
  addr += ROUND_UP(fdvt_fld_leafnode_forest04_size, AIE_ALIGN);

  memcpy(addr, fdvt_fld_leafnode_forest05_7sp,
    sizeof(fdvt_fld_leafnode_forest05_7sp));
  addr += ROUND_UP(fdvt_fld_leafnode_forest05_size, AIE_ALIGN);

  memcpy(addr, fdvt_fld_leafnode_forest06_7sp,
    sizeof(fdvt_fld_leafnode_forest06_7sp));
  addr += ROUND_UP(fdvt_fld_leafnode_forest06_size, AIE_ALIGN);

  memcpy(addr, fdvt_fld_leafnode_forest07_7sp,
    sizeof(fdvt_fld_leafnode_forest07_7sp));
  addr += ROUND_UP(fdvt_fld_leafnode_forest07_size, AIE_ALIGN);

  memcpy(addr, fdvt_fld_leafnode_forest08_7sp,
    sizeof(fdvt_fld_leafnode_forest08_7sp));
  addr += ROUND_UP(fdvt_fld_leafnode_forest08_size, AIE_ALIGN);

  memcpy(addr, fdvt_fld_leafnode_forest09_7sp,
    sizeof(fdvt_fld_leafnode_forest09_7sp));
  addr += ROUND_UP(fdvt_fld_leafnode_forest09_size, AIE_ALIGN);

  memcpy(addr, fdvt_fld_leafnode_forest10_7sp,
    sizeof(fdvt_fld_leafnode_forest10_7sp));
  addr += ROUND_UP(fdvt_fld_leafnode_forest10_size, AIE_ALIGN);

  memcpy(addr, fdvt_fld_leafnode_forest11_7sp,
    sizeof(fdvt_fld_leafnode_forest11_7sp));
  addr += ROUND_UP(fdvt_fld_leafnode_forest11_size, AIE_ALIGN);

  memcpy(addr, fdvt_fld_leafnode_forest12_7sp,
    sizeof(fdvt_fld_leafnode_forest12_7sp));
  addr += ROUND_UP(fdvt_fld_leafnode_forest12_size, AIE_ALIGN);

  memcpy(addr, fdvt_fld_leafnode_forest13_7sp,
    sizeof(fdvt_fld_leafnode_forest13_7sp));
  addr += ROUND_UP(fdvt_fld_leafnode_forest13_size, AIE_ALIGN);

  memcpy(addr, fdvt_fld_leafnode_forest14_7sp,
    sizeof(fdvt_fld_leafnode_forest14_7sp));
  addr += ROUND_UP(fdvt_fld_leafnode_forest14_size, AIE_ALIGN);

  /* fld tree forest cv weight model */
  memcpy(addr, fdvt_fld_tree_forest00_cv_weight_7sp,
    sizeof(fdvt_fld_tree_forest00_cv_weight_7sp));
  addr += ROUND_UP(fdvt_fld_tree_forest00_cv_weight_size, AIE_ALIGN);

  memcpy(addr, fdvt_fld_tree_forest01_cv_weight_7sp,
    sizeof(fdvt_fld_tree_forest01_cv_weight_7sp));
  addr += ROUND_UP(fdvt_fld_tree_forest01_cv_weight_size, AIE_ALIGN);

  memcpy(addr, fdvt_fld_tree_forest02_cv_weight_7sp,
    sizeof(fdvt_fld_tree_forest02_cv_weight_7sp));
  addr += ROUND_UP(fdvt_fld_tree_forest02_cv_weight_size, AIE_ALIGN);

  memcpy(addr, fdvt_fld_tree_forest03_cv_weight_7sp,
    sizeof(fdvt_fld_tree_forest03_cv_weight_7sp));
  addr += ROUND_UP(fdvt_fld_tree_forest03_cv_weight_size, AIE_ALIGN);

  memcpy(addr, fdvt_fld_tree_forest04_cv_weight_7sp,
    sizeof(fdvt_fld_tree_forest04_cv_weight_7sp));
  addr += ROUND_UP(fdvt_fld_tree_forest04_cv_weight_size, AIE_ALIGN);

  memcpy(addr, fdvt_fld_tree_forest05_cv_weight_7sp,
    sizeof(fdvt_fld_tree_forest05_cv_weight_7sp));
  addr += ROUND_UP(fdvt_fld_tree_forest05_cv_weight_size, AIE_ALIGN);

  memcpy(addr, fdvt_fld_tree_forest06_cv_weight_7sp,
    sizeof(fdvt_fld_tree_forest06_cv_weight_7sp));
  addr += ROUND_UP(fdvt_fld_tree_forest06_cv_weight_size, AIE_ALIGN);

  memcpy(addr, fdvt_fld_tree_forest07_cv_weight_7sp,
    sizeof(fdvt_fld_tree_forest07_cv_weight_7sp));
  addr += ROUND_UP(fdvt_fld_tree_forest07_cv_weight_size, AIE_ALIGN);

  memcpy(addr, fdvt_fld_tree_forest08_cv_weight_7sp,
    sizeof(fdvt_fld_tree_forest08_cv_weight_7sp));
  addr += ROUND_UP(fdvt_fld_tree_forest08_cv_weight_size, AIE_ALIGN);

  memcpy(addr, fdvt_fld_tree_forest09_cv_weight_7sp,
    sizeof(fdvt_fld_tree_forest09_cv_weight_7sp));
  addr += ROUND_UP(fdvt_fld_tree_forest09_cv_weight_size, AIE_ALIGN);

  memcpy(addr, fdvt_fld_tree_forest10_cv_weight_7sp,
    sizeof(fdvt_fld_tree_forest10_cv_weight_7sp));
  addr += ROUND_UP(fdvt_fld_tree_forest10_cv_weight_size, AIE_ALIGN);

  memcpy(addr, fdvt_fld_tree_forest11_cv_weight_7sp,
    sizeof(fdvt_fld_tree_forest11_cv_weight_7sp));
  addr += ROUND_UP(fdvt_fld_tree_forest11_cv_weight_size, AIE_ALIGN);

  memcpy(addr, fdvt_fld_tree_forest12_cv_weight_7sp,
    sizeof(fdvt_fld_tree_forest12_cv_weight_7sp));
  addr += ROUND_UP(fdvt_fld_tree_forest12_cv_weight_size, AIE_ALIGN);

  memcpy(addr, fdvt_fld_tree_forest13_cv_weight_7sp,
    sizeof(fdvt_fld_tree_forest13_cv_weight_7sp));
  addr += ROUND_UP(fdvt_fld_tree_forest13_cv_weight_size, AIE_ALIGN);

  memcpy(addr, fdvt_fld_tree_forest14_cv_weight_7sp,
    sizeof(fdvt_fld_tree_forest14_cv_weight_7sp));
  addr += ROUND_UP(fdvt_fld_tree_forest14_cv_weight_size, AIE_ALIGN);

  /* fld tree forest init shape model */
  memcpy(addr, fdvt_fld_tree_forest00_init_shape_7sp,
    sizeof(fdvt_fld_tree_forest00_init_shape_7sp));
  addr += ROUND_UP(fdvt_fld_tree_forest00_init_shape_size, AIE_ALIGN);

  /* fld tree forest tree node model */
  memcpy(addr, fdvt_fld_tree_forest00_tree_node_7sp,
    sizeof(fdvt_fld_tree_forest00_tree_node_7sp));
  addr += ROUND_UP(fdvt_fld_tree_forest00_tree_node_size, AIE_ALIGN);

  memcpy(addr, fdvt_fld_tree_forest01_tree_node_7sp,
    sizeof(fdvt_fld_tree_forest01_tree_node_7sp));
  addr += ROUND_UP(fdvt_fld_tree_forest01_tree_node_size, AIE_ALIGN);

  memcpy(addr, fdvt_fld_tree_forest02_tree_node_7sp,
    sizeof(fdvt_fld_tree_forest02_tree_node_7sp));
  addr += ROUND_UP(fdvt_fld_tree_forest02_tree_node_size, AIE_ALIGN);

  memcpy(addr, fdvt_fld_tree_forest03_tree_node_7sp,
    sizeof(fdvt_fld_tree_forest03_tree_node_7sp));
  addr += ROUND_UP(fdvt_fld_tree_forest03_tree_node_size, AIE_ALIGN);

  memcpy(addr, fdvt_fld_tree_forest04_tree_node_7sp,
    sizeof(fdvt_fld_tree_forest04_tree_node_7sp));
  addr += ROUND_UP(fdvt_fld_tree_forest04_tree_node_size, AIE_ALIGN);

  memcpy(addr, fdvt_fld_tree_forest05_tree_node_7sp,
    sizeof(fdvt_fld_tree_forest05_tree_node_7sp));
  addr += ROUND_UP(fdvt_fld_tree_forest05_tree_node_size, AIE_ALIGN);

  memcpy(addr, fdvt_fld_tree_forest06_tree_node_7sp,
    sizeof(fdvt_fld_tree_forest06_tree_node_7sp));
  addr += ROUND_UP(fdvt_fld_tree_forest06_tree_node_size, AIE_ALIGN);

  memcpy(addr, fdvt_fld_tree_forest07_tree_node_7sp,
    sizeof(fdvt_fld_tree_forest07_tree_node_7sp));
  addr += ROUND_UP(fdvt_fld_tree_forest07_tree_node_size, AIE_ALIGN);

  memcpy(addr, fdvt_fld_tree_forest08_tree_node_7sp,
    sizeof(fdvt_fld_tree_forest08_tree_node_7sp));
  addr += ROUND_UP(fdvt_fld_tree_forest08_tree_node_size, AIE_ALIGN);

  memcpy(addr, fdvt_fld_tree_forest09_tree_node_7sp,
    sizeof(fdvt_fld_tree_forest09_tree_node_7sp));
  addr += ROUND_UP(fdvt_fld_tree_forest09_tree_node_size, AIE_ALIGN);

  memcpy(addr, fdvt_fld_tree_forest10_tree_node_7sp,
    sizeof(fdvt_fld_tree_forest10_tree_node_7sp));
  addr += ROUND_UP(fdvt_fld_tree_forest10_tree_node_size, AIE_ALIGN);

  memcpy(addr, fdvt_fld_tree_forest11_tree_node_7sp,
    sizeof(fdvt_fld_tree_forest11_tree_node_7sp));
  addr += ROUND_UP(fdvt_fld_tree_forest11_tree_node_size, AIE_ALIGN);

  memcpy(addr, fdvt_fld_tree_forest12_tree_node_7sp,
    sizeof(fdvt_fld_tree_forest12_tree_node_7sp));
  addr += ROUND_UP(fdvt_fld_tree_forest12_tree_node_size, AIE_ALIGN);

  memcpy(addr, fdvt_fld_tree_forest13_tree_node_7sp,
    sizeof(fdvt_fld_tree_forest13_tree_node_7sp));
  addr += ROUND_UP(fdvt_fld_tree_forest13_tree_node_size, AIE_ALIGN);

  memcpy(addr, fdvt_fld_tree_forest14_tree_node_7sp,
    sizeof(fdvt_fld_tree_forest14_tree_node_7sp));
}
#else
static void fill_aie_config(uint8_t* &addr) {
  unsigned i = 0;

  /* rs config */
  memcpy(addr, fdvt_rs_confi_frame01_7s, sizeof(fdvt_rs_confi_frame01_7s));
  addr += ROUND_UP(fdvt_rs_confi_frame01_size, AIE_ALIGN);

  /* yuv2rgb config */
  memcpy(addr, fdvt_yuv2rgb_confi_frame01_7s,
    sizeof(fdvt_yuv2rgb_confi_frame01_7s));
  addr += ROUND_UP(fdvt_yuv2rgb_confi_frame01_size, AIE_ALIGN);

  for (i = 0; i < MAX_ENQUE_FRAME_NUM; i++) {
    memcpy(addr, attr_yuv2rgb_confi_frame01_7s,
      sizeof(attr_yuv2rgb_confi_frame01_7s));
    addr += ROUND_UP(attr_yuv2rgb_confi_frame01_size, AIE_ALIGN);
  }

  /* fd config */
  memcpy(addr, fdvt_fd_confi_frame01_7s, sizeof(fdvt_fd_confi_frame01_7s));
  addr += ROUND_UP(fdvt_fd_confi_frame01_size, AIE_ALIGN);

  for (i = 0; i < MAX_ENQUE_FRAME_NUM; i++) {
    memcpy(addr, attr_fd_confi_frame01_7s, sizeof(attr_fd_confi_frame01_7s));
    addr += ROUND_UP(attr_fd_confi_frame01_size, AIE_ALIGN);
  }
}

static void fill_aie_fd_kernel(uint8_t* &addr) {
  memcpy(addr, fdvt_kernel_bias_loop00_0_frame01_7s,
    sizeof(fdvt_kernel_bias_loop00_0_frame01_7s));
  addr += ROUND_UP(fdvt_kernel_bias_loop00_0_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop00_1_frame01_7s,
    sizeof(fdvt_kernel_bias_loop00_1_frame01_7s));
  addr += ROUND_UP(fdvt_kernel_bias_loop00_1_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop01_0_frame01_7s,
    sizeof(fdvt_kernel_bias_loop01_0_frame01_7s));
  addr += ROUND_UP(fdvt_kernel_bias_loop01_0_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop01_1_frame01_7s,
    sizeof(fdvt_kernel_bias_loop01_1_frame01_7s));
  addr += ROUND_UP(fdvt_kernel_bias_loop01_1_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop02_0_frame01_7s,
    sizeof(fdvt_kernel_bias_loop02_0_frame01_7s));
  addr += ROUND_UP(fdvt_kernel_bias_loop02_0_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop02_1_frame01_7s,
    sizeof(fdvt_kernel_bias_loop02_1_frame01_7s));
  addr += ROUND_UP(fdvt_kernel_bias_loop02_1_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop03_0_frame01_7s,
    sizeof(fdvt_kernel_bias_loop03_0_frame01_7s));
  addr += ROUND_UP(fdvt_kernel_bias_loop03_0_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop03_1_frame01_7s,
    sizeof(fdvt_kernel_bias_loop03_1_frame01_7s));
  addr += ROUND_UP(fdvt_kernel_bias_loop03_1_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop04_0_frame01_7s,
    sizeof(fdvt_kernel_bias_loop04_0_frame01_7s));
  addr += ROUND_UP(fdvt_kernel_bias_loop04_0_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop04_1_frame01_7s,
    sizeof(fdvt_kernel_bias_loop04_1_frame01_7s));
  addr += ROUND_UP(fdvt_kernel_bias_loop04_1_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop05_0_frame01_7s,
    sizeof(fdvt_kernel_bias_loop05_0_frame01_7s));
  addr += ROUND_UP(fdvt_kernel_bias_loop05_0_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop05_1_frame01_7s,
    sizeof(fdvt_kernel_bias_loop05_1_frame01_7s));
  addr += ROUND_UP(fdvt_kernel_bias_loop05_1_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop06_0_frame01_7s,
    sizeof(fdvt_kernel_bias_loop06_0_frame01_7s));
  addr += ROUND_UP(fdvt_kernel_bias_loop06_0_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop06_1_frame01_7s,
    sizeof(fdvt_kernel_bias_loop06_1_frame01_7s));
  addr += ROUND_UP(fdvt_kernel_bias_loop06_1_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop07_0_frame01_7s,
    sizeof(fdvt_kernel_bias_loop07_0_frame01_7s));
  addr += ROUND_UP(fdvt_kernel_bias_loop07_0_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop07_1_frame01_7s,
    sizeof(fdvt_kernel_bias_loop07_1_frame01_7s));
  addr += ROUND_UP(fdvt_kernel_bias_loop07_1_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop08_0_frame01_7s,
    sizeof(fdvt_kernel_bias_loop08_0_frame01_7s));
  addr += ROUND_UP(fdvt_kernel_bias_loop08_0_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop08_1_frame01_7s,
    sizeof(fdvt_kernel_bias_loop08_1_frame01_7s));
  addr += ROUND_UP(fdvt_kernel_bias_loop08_1_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop09_0_frame01_7s,
    sizeof(fdvt_kernel_bias_loop09_0_frame01_7s));
  addr += ROUND_UP(fdvt_kernel_bias_loop09_0_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop09_1_frame01_7s,
    sizeof(fdvt_kernel_bias_loop09_1_frame01_7s));
  addr += ROUND_UP(fdvt_kernel_bias_loop09_1_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop10_0_frame01_7s,
    sizeof(fdvt_kernel_bias_loop10_0_frame01_7s));
  addr += ROUND_UP(fdvt_kernel_bias_loop10_0_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop10_1_frame01_7s,
    sizeof(fdvt_kernel_bias_loop10_1_frame01_7s));
  addr += ROUND_UP(fdvt_kernel_bias_loop10_1_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop11_0_frame01_7s,
    sizeof(fdvt_kernel_bias_loop11_0_frame01_7s));
  addr += ROUND_UP(fdvt_kernel_bias_loop11_0_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop11_1_frame01_7s,
    sizeof(fdvt_kernel_bias_loop11_1_frame01_7s));
  addr += ROUND_UP(fdvt_kernel_bias_loop11_1_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop12_0_frame01_7s,
    sizeof(fdvt_kernel_bias_loop12_0_frame01_7s));
  addr += ROUND_UP(fdvt_kernel_bias_loop12_0_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop12_1_frame01_7s,
    sizeof(fdvt_kernel_bias_loop12_1_frame01_7s));
  addr += ROUND_UP(fdvt_kernel_bias_loop12_1_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop13_0_frame01_7s,
    sizeof(fdvt_kernel_bias_loop13_0_frame01_7s));
  addr += ROUND_UP(fdvt_kernel_bias_loop13_0_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop13_1_frame01_7s,
    sizeof(fdvt_kernel_bias_loop13_1_frame01_7s));
  addr += ROUND_UP(fdvt_kernel_bias_loop13_1_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop14_0_frame01_7s,
    sizeof(fdvt_kernel_bias_loop14_0_frame01_7s));
  addr += ROUND_UP(fdvt_kernel_bias_loop14_0_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop14_1_frame01_7s,
    sizeof(fdvt_kernel_bias_loop14_1_frame01_7s));
  addr += ROUND_UP(fdvt_kernel_bias_loop14_1_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop15_0_frame01_7s,
    sizeof(fdvt_kernel_bias_loop15_0_frame01_7s));
  addr += ROUND_UP(fdvt_kernel_bias_loop15_0_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop15_1_frame01_7s,
    sizeof(fdvt_kernel_bias_loop15_1_frame01_7s));
  addr += ROUND_UP(fdvt_kernel_bias_loop15_1_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop16_0_frame01_7s,
    sizeof(fdvt_kernel_bias_loop16_0_frame01_7s));
  addr += ROUND_UP(fdvt_kernel_bias_loop16_0_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop16_1_frame01_7s,
    sizeof(fdvt_kernel_bias_loop16_1_frame01_7s));
  addr += ROUND_UP(fdvt_kernel_bias_loop16_1_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop17_0_frame01_7s,
    sizeof(fdvt_kernel_bias_loop17_0_frame01_7s));
  addr += ROUND_UP(fdvt_kernel_bias_loop17_0_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop17_1_frame01_7s,
    sizeof(fdvt_kernel_bias_loop17_1_frame01_7s));
  addr += ROUND_UP(fdvt_kernel_bias_loop17_1_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop18_0_frame01_7s,
    sizeof(fdvt_kernel_bias_loop18_0_frame01_7s));
  addr += ROUND_UP(fdvt_kernel_bias_loop18_0_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop18_1_frame01_7s,
    sizeof(fdvt_kernel_bias_loop18_1_frame01_7s));
  addr += ROUND_UP(fdvt_kernel_bias_loop18_1_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop19_0_frame01_7s,
    sizeof(fdvt_kernel_bias_loop19_0_frame01_7s));
  addr += ROUND_UP(fdvt_kernel_bias_loop19_0_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop19_1_frame01_7s,
    sizeof(fdvt_kernel_bias_loop19_1_frame01_7s));
  addr += ROUND_UP(fdvt_kernel_bias_loop19_1_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop20_0_frame01_7s,
    sizeof(fdvt_kernel_bias_loop20_0_frame01_7s));
  addr += ROUND_UP(fdvt_kernel_bias_loop20_0_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop20_1_frame01_7s,
    sizeof(fdvt_kernel_bias_loop20_1_frame01_7s));
  addr += ROUND_UP(fdvt_kernel_bias_loop20_1_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop21_0_frame01_7s,
    sizeof(fdvt_kernel_bias_loop21_0_frame01_7s));
  addr += ROUND_UP(fdvt_kernel_bias_loop21_0_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop21_1_frame01_7s,
    sizeof(fdvt_kernel_bias_loop21_1_frame01_7s));
  addr += ROUND_UP(fdvt_kernel_bias_loop21_1_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop22_0_frame01_7s,
    sizeof(fdvt_kernel_bias_loop22_0_frame01_7s));
  addr += ROUND_UP(fdvt_kernel_bias_loop22_0_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop22_1_frame01_7s,
    sizeof(fdvt_kernel_bias_loop22_1_frame01_7s));
  addr += ROUND_UP(fdvt_kernel_bias_loop22_1_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop23_0_frame01_7s,
    sizeof(fdvt_kernel_bias_loop23_0_frame01_7s));
  addr += ROUND_UP(fdvt_kernel_bias_loop23_0_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop23_1_frame01_7s,
    sizeof(fdvt_kernel_bias_loop23_1_frame01_7s));
  addr += ROUND_UP(fdvt_kernel_bias_loop23_1_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop24_0_frame01_7s,
    sizeof(fdvt_kernel_bias_loop24_0_frame01_7s));
  addr += ROUND_UP(fdvt_kernel_bias_loop24_0_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop24_1_frame01_7s,
    sizeof(fdvt_kernel_bias_loop24_1_frame01_7s));
  addr += ROUND_UP(fdvt_kernel_bias_loop24_1_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop25_0_frame01_7s,
    sizeof(fdvt_kernel_bias_loop25_0_frame01_7s));
  addr += ROUND_UP(fdvt_kernel_bias_loop25_0_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop25_1_frame01_7s,
    sizeof(fdvt_kernel_bias_loop25_1_frame01_7s));
  addr += ROUND_UP(fdvt_kernel_bias_loop25_1_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop26_0_frame01_7s,
    sizeof(fdvt_kernel_bias_loop26_0_frame01_7s));
  addr += ROUND_UP(fdvt_kernel_bias_loop26_0_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop26_1_frame01_7s,
    sizeof(fdvt_kernel_bias_loop26_1_frame01_7s));
  addr += ROUND_UP(fdvt_kernel_bias_loop26_1_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop27_0_frame01_7s,
    sizeof(fdvt_kernel_bias_loop27_0_frame01_7s));
  addr += ROUND_UP(fdvt_kernel_bias_loop27_0_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop27_1_frame01_7s,
    sizeof(fdvt_kernel_bias_loop27_1_frame01_7s));
  addr += ROUND_UP(fdvt_kernel_bias_loop27_1_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop29_0_frame01_7s,
    sizeof(fdvt_kernel_bias_loop29_0_frame01_7s));
  addr += ROUND_UP(fdvt_kernel_bias_loop29_0_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop29_1_frame01_7s,
    sizeof(fdvt_kernel_bias_loop29_1_frame01_7s));
  addr += ROUND_UP(fdvt_kernel_bias_loop29_1_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop30_0_frame01_7s,
    sizeof(fdvt_kernel_bias_loop30_0_frame01_7s));
  addr += ROUND_UP(fdvt_kernel_bias_loop30_0_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop30_1_frame01_7s,
    sizeof(fdvt_kernel_bias_loop30_1_frame01_7s));
  addr += ROUND_UP(fdvt_kernel_bias_loop30_1_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop31_0_frame01_7s,
    sizeof(fdvt_kernel_bias_loop31_0_frame01_7s));
  addr += ROUND_UP(fdvt_kernel_bias_loop31_0_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop31_1_frame01_7s,
    sizeof(fdvt_kernel_bias_loop31_1_frame01_7s));
  addr += ROUND_UP(fdvt_kernel_bias_loop31_1_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop32_0_frame01_7s,
    sizeof(fdvt_kernel_bias_loop32_0_frame01_7s));
  addr += ROUND_UP(fdvt_kernel_bias_loop32_0_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop32_1_frame01_7s,
    sizeof(fdvt_kernel_bias_loop32_1_frame01_7s));
  addr += ROUND_UP(fdvt_kernel_bias_loop32_1_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop33_0_frame01_7s,
    sizeof(fdvt_kernel_bias_loop33_0_frame01_7s));
  addr += ROUND_UP(fdvt_kernel_bias_loop33_0_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop33_1_frame01_7s,
    sizeof(fdvt_kernel_bias_loop33_1_frame01_7s));
  addr += ROUND_UP(fdvt_kernel_bias_loop33_1_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop34_0_frame01_7s,
    sizeof(fdvt_kernel_bias_loop34_0_frame01_7s));
  addr += ROUND_UP(fdvt_kernel_bias_loop34_0_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop34_1_frame01_7s,
    sizeof(fdvt_kernel_bias_loop34_1_frame01_7s));
  addr += ROUND_UP(fdvt_kernel_bias_loop34_1_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop35_0_frame01_7s,
    sizeof(fdvt_kernel_bias_loop35_0_frame01_7s));
  addr += ROUND_UP(fdvt_kernel_bias_loop35_0_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop35_1_frame01_7s,
    sizeof(fdvt_kernel_bias_loop35_1_frame01_7s));
  addr += ROUND_UP(fdvt_kernel_bias_loop35_1_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop36_0_frame01_7s,
    sizeof(fdvt_kernel_bias_loop36_0_frame01_7s));
  addr += ROUND_UP(fdvt_kernel_bias_loop36_0_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop36_1_frame01_7s,
    sizeof(fdvt_kernel_bias_loop36_1_frame01_7s));
  addr += ROUND_UP(fdvt_kernel_bias_loop36_1_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop37_0_frame01_7s,
    sizeof(fdvt_kernel_bias_loop37_0_frame01_7s));
  addr += ROUND_UP(fdvt_kernel_bias_loop37_0_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop37_1_frame01_7s,
    sizeof(fdvt_kernel_bias_loop37_1_frame01_7s));
  addr += ROUND_UP(fdvt_kernel_bias_loop37_1_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop38_0_frame01_7s,
    sizeof(fdvt_kernel_bias_loop38_0_frame01_7s));
  addr += ROUND_UP(fdvt_kernel_bias_loop38_0_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop38_1_frame01_7s,
    sizeof(fdvt_kernel_bias_loop38_1_frame01_7s));
  addr += ROUND_UP(fdvt_kernel_bias_loop38_1_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop39_0_frame01_7s,
    sizeof(fdvt_kernel_bias_loop39_0_frame01_7s));
  addr += ROUND_UP(fdvt_kernel_bias_loop39_0_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop39_1_frame01_7s,
    sizeof(fdvt_kernel_bias_loop39_1_frame01_7s));
  addr += ROUND_UP(fdvt_kernel_bias_loop39_1_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop40_0_frame01_7s,
    sizeof(fdvt_kernel_bias_loop40_0_frame01_7s));
  addr += ROUND_UP(fdvt_kernel_bias_loop40_0_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop40_1_frame01_7s,
    sizeof(fdvt_kernel_bias_loop40_1_frame01_7s));
  addr += ROUND_UP(fdvt_kernel_bias_loop40_1_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop41_0_frame01_7s,
    sizeof(fdvt_kernel_bias_loop41_0_frame01_7s));
  addr += ROUND_UP(fdvt_kernel_bias_loop41_0_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop41_1_frame01_7s,
    sizeof(fdvt_kernel_bias_loop41_1_frame01_7s));
  addr += ROUND_UP(fdvt_kernel_bias_loop41_1_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop42_0_frame01_7s,
    sizeof(fdvt_kernel_bias_loop42_0_frame01_7s));
  addr += ROUND_UP(fdvt_kernel_bias_loop42_0_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop42_1_frame01_7s,
    sizeof(fdvt_kernel_bias_loop42_1_frame01_7s));
  addr += ROUND_UP(fdvt_kernel_bias_loop42_1_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop43_0_frame01_7s,
    sizeof(fdvt_kernel_bias_loop43_0_frame01_7s));
  addr += ROUND_UP(fdvt_kernel_bias_loop43_0_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop43_1_frame01_7s,
    sizeof(fdvt_kernel_bias_loop43_1_frame01_7s));
  addr += ROUND_UP(fdvt_kernel_bias_loop43_1_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop44_0_frame01_7s,
    sizeof(fdvt_kernel_bias_loop44_0_frame01_7s));
  addr += ROUND_UP(fdvt_kernel_bias_loop44_0_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop44_1_frame01_7s,
    sizeof(fdvt_kernel_bias_loop44_1_frame01_7s));
  addr += ROUND_UP(fdvt_kernel_bias_loop44_1_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop45_0_frame01_7s,
    sizeof(fdvt_kernel_bias_loop45_0_frame01_7s));
  addr += ROUND_UP(fdvt_kernel_bias_loop45_0_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop45_1_frame01_7s,
    sizeof(fdvt_kernel_bias_loop45_1_frame01_7s));
  addr += ROUND_UP(fdvt_kernel_bias_loop45_1_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop46_0_frame01_7s,
    sizeof(fdvt_kernel_bias_loop46_0_frame01_7s));
  addr += ROUND_UP(fdvt_kernel_bias_loop46_0_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop46_1_frame01_7s,
    sizeof(fdvt_kernel_bias_loop46_1_frame01_7s));
  addr += ROUND_UP(fdvt_kernel_bias_loop46_1_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop47_0_frame01_7s,
    sizeof(fdvt_kernel_bias_loop47_0_frame01_7s));
  addr += ROUND_UP(fdvt_kernel_bias_loop47_0_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop47_1_frame01_7s,
    sizeof(fdvt_kernel_bias_loop47_1_frame01_7s));
  addr += ROUND_UP(fdvt_kernel_bias_loop47_1_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop48_0_frame01_7s,
    sizeof(fdvt_kernel_bias_loop48_0_frame01_7s));
  addr += ROUND_UP(fdvt_kernel_bias_loop48_0_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop48_1_frame01_7s,
    sizeof(fdvt_kernel_bias_loop48_1_frame01_7s));
  addr += ROUND_UP(fdvt_kernel_bias_loop48_1_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop49_0_frame01_7s,
    sizeof(fdvt_kernel_bias_loop49_0_frame01_7s));
  addr += ROUND_UP(fdvt_kernel_bias_loop49_0_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop49_1_frame01_7s,
    sizeof(fdvt_kernel_bias_loop49_1_frame01_7s));
  addr += ROUND_UP(fdvt_kernel_bias_loop49_1_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop50_0_frame01_7s,
    sizeof(fdvt_kernel_bias_loop50_0_frame01_7s));
  addr += ROUND_UP(fdvt_kernel_bias_loop50_0_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop50_1_frame01_7s,
    sizeof(fdvt_kernel_bias_loop50_1_frame01_7s));
  addr += ROUND_UP(fdvt_kernel_bias_loop50_1_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop51_0_frame01_7s,
    sizeof(fdvt_kernel_bias_loop51_0_frame01_7s));
  addr += ROUND_UP(fdvt_kernel_bias_loop51_0_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop51_1_frame01_7s,
    sizeof(fdvt_kernel_bias_loop51_1_frame01_7s));
  addr += ROUND_UP(fdvt_kernel_bias_loop51_1_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop52_0_frame01_7s,
    sizeof(fdvt_kernel_bias_loop52_0_frame01_7s));
  addr += ROUND_UP(fdvt_kernel_bias_loop52_0_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop52_1_frame01_7s,
    sizeof(fdvt_kernel_bias_loop52_1_frame01_7s));
  addr += ROUND_UP(fdvt_kernel_bias_loop52_1_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop53_0_frame01_7s,
    sizeof(fdvt_kernel_bias_loop53_0_frame01_7s));
  addr += ROUND_UP(fdvt_kernel_bias_loop53_0_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop53_1_frame01_7s,
    sizeof(fdvt_kernel_bias_loop53_1_frame01_7s));
  addr += ROUND_UP(fdvt_kernel_bias_loop53_1_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop54_0_frame01_7s,
    sizeof(fdvt_kernel_bias_loop54_0_frame01_7s));
  addr += ROUND_UP(fdvt_kernel_bias_loop54_0_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop54_1_frame01_7s,
    sizeof(fdvt_kernel_bias_loop54_1_frame01_7s));
  addr += ROUND_UP(fdvt_kernel_bias_loop54_1_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop55_0_frame01_7s,
    sizeof(fdvt_kernel_bias_loop55_0_frame01_7s));
  addr += ROUND_UP(fdvt_kernel_bias_loop55_0_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop55_1_frame01_7s,
    sizeof(fdvt_kernel_bias_loop55_1_frame01_7s));
  addr += ROUND_UP(fdvt_kernel_bias_loop55_1_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop56_0_frame01_7s,
    sizeof(fdvt_kernel_bias_loop56_0_frame01_7s));
  addr += ROUND_UP(fdvt_kernel_bias_loop56_0_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop56_1_frame01_7s,
    sizeof(fdvt_kernel_bias_loop56_1_frame01_7s));
  addr += ROUND_UP(fdvt_kernel_bias_loop56_1_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop58_0_frame01_7s,
    sizeof(fdvt_kernel_bias_loop58_0_frame01_7s));
  addr += ROUND_UP(fdvt_kernel_bias_loop58_0_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop58_1_frame01_7s,
    sizeof(fdvt_kernel_bias_loop58_1_frame01_7s));
  addr += ROUND_UP(fdvt_kernel_bias_loop58_1_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop59_0_frame01_7s,
    sizeof(fdvt_kernel_bias_loop59_0_frame01_7s));
  addr += ROUND_UP(fdvt_kernel_bias_loop59_0_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop59_1_frame01_7s,
    sizeof(fdvt_kernel_bias_loop59_1_frame01_7s));
  addr += ROUND_UP(fdvt_kernel_bias_loop59_1_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop60_0_frame01_7s,
    sizeof(fdvt_kernel_bias_loop60_0_frame01_7s));
  addr += ROUND_UP(fdvt_kernel_bias_loop60_0_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop60_1_frame01_7s,
    sizeof(fdvt_kernel_bias_loop60_1_frame01_7s));
  addr += ROUND_UP(fdvt_kernel_bias_loop60_1_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop61_0_frame01_7s,
    sizeof(fdvt_kernel_bias_loop61_0_frame01_7s));
  addr += ROUND_UP(fdvt_kernel_bias_loop61_0_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop61_1_frame01_7s,
    sizeof(fdvt_kernel_bias_loop61_1_frame01_7s));
  addr += ROUND_UP(fdvt_kernel_bias_loop61_1_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop62_0_frame01_7s,
    sizeof(fdvt_kernel_bias_loop62_0_frame01_7s));
  addr += ROUND_UP(fdvt_kernel_bias_loop62_0_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop62_1_frame01_7s,
    sizeof(fdvt_kernel_bias_loop62_1_frame01_7s));
  addr += ROUND_UP(fdvt_kernel_bias_loop62_1_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop63_0_frame01_7s,
    sizeof(fdvt_kernel_bias_loop63_0_frame01_7s));
  addr += ROUND_UP(fdvt_kernel_bias_loop63_0_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop63_1_frame01_7s,
    sizeof(fdvt_kernel_bias_loop63_1_frame01_7s));
  addr += ROUND_UP(fdvt_kernel_bias_loop63_1_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop64_0_frame01_7s,
    sizeof(fdvt_kernel_bias_loop64_0_frame01_7s));
  addr += ROUND_UP(fdvt_kernel_bias_loop64_0_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop64_1_frame01_7s,
    sizeof(fdvt_kernel_bias_loop64_1_frame01_7s));
  addr += ROUND_UP(fdvt_kernel_bias_loop64_1_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop65_0_frame01_7s,
    sizeof(fdvt_kernel_bias_loop65_0_frame01_7s));
  addr += ROUND_UP(fdvt_kernel_bias_loop65_0_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop65_1_frame01_7s,
    sizeof(fdvt_kernel_bias_loop65_1_frame01_7s));
  addr += ROUND_UP(fdvt_kernel_bias_loop65_1_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop66_0_frame01_7s,
    sizeof(fdvt_kernel_bias_loop66_0_frame01_7s));
  addr += ROUND_UP(fdvt_kernel_bias_loop66_0_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop66_1_frame01_7s,
    sizeof(fdvt_kernel_bias_loop66_1_frame01_7s));
  addr += ROUND_UP(fdvt_kernel_bias_loop66_1_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop67_0_frame01_7s,
    sizeof(fdvt_kernel_bias_loop67_0_frame01_7s));
  addr += ROUND_UP(fdvt_kernel_bias_loop67_0_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop67_1_frame01_7s,
    sizeof(fdvt_kernel_bias_loop67_1_frame01_7s));
  addr += ROUND_UP(fdvt_kernel_bias_loop67_1_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop68_0_frame01_7s,
    sizeof(fdvt_kernel_bias_loop68_0_frame01_7s));
  addr += ROUND_UP(fdvt_kernel_bias_loop68_0_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop68_1_frame01_7s,
    sizeof(fdvt_kernel_bias_loop68_1_frame01_7s));
  addr += ROUND_UP(fdvt_kernel_bias_loop68_1_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop69_0_frame01_7s,
    sizeof(fdvt_kernel_bias_loop69_0_frame01_7s));
  addr += ROUND_UP(fdvt_kernel_bias_loop69_0_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop69_1_frame01_7s,
    sizeof(fdvt_kernel_bias_loop69_1_frame01_7s));
  addr += ROUND_UP(fdvt_kernel_bias_loop69_1_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop70_0_frame01_7s,
    sizeof(fdvt_kernel_bias_loop70_0_frame01_7s));
  addr += ROUND_UP(fdvt_kernel_bias_loop70_0_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop70_1_frame01_7s,
    sizeof(fdvt_kernel_bias_loop70_1_frame01_7s));
  addr += ROUND_UP(fdvt_kernel_bias_loop70_1_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop71_0_frame01_7s,
    sizeof(fdvt_kernel_bias_loop71_0_frame01_7s));
  addr += ROUND_UP(fdvt_kernel_bias_loop71_0_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop71_1_frame01_7s,
    sizeof(fdvt_kernel_bias_loop71_1_frame01_7s));
  addr += ROUND_UP(fdvt_kernel_bias_loop71_1_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop72_0_frame01_7s,
    sizeof(fdvt_kernel_bias_loop72_0_frame01_7s));
  addr += ROUND_UP(fdvt_kernel_bias_loop72_0_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop72_1_frame01_7s,
    sizeof(fdvt_kernel_bias_loop72_1_frame01_7s));
  addr += ROUND_UP(fdvt_kernel_bias_loop72_1_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop73_0_frame01_7s,
    sizeof(fdvt_kernel_bias_loop73_0_frame01_7s));
  addr += ROUND_UP(fdvt_kernel_bias_loop73_0_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop73_1_frame01_7s,
    sizeof(fdvt_kernel_bias_loop73_1_frame01_7s));
  addr += ROUND_UP(fdvt_kernel_bias_loop73_1_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop74_0_frame01_7s,
    sizeof(fdvt_kernel_bias_loop74_0_frame01_7s));
  addr += ROUND_UP(fdvt_kernel_bias_loop74_0_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop74_1_frame01_7s,
    sizeof(fdvt_kernel_bias_loop74_1_frame01_7s));
  addr += ROUND_UP(fdvt_kernel_bias_loop74_1_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop75_0_frame01_7s,
    sizeof(fdvt_kernel_bias_loop75_0_frame01_7s));
  addr += ROUND_UP(fdvt_kernel_bias_loop75_0_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop75_1_frame01_7s,
    sizeof(fdvt_kernel_bias_loop75_1_frame01_7s));
  addr += ROUND_UP(fdvt_kernel_bias_loop75_1_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop76_0_frame01_7s,
    sizeof(fdvt_kernel_bias_loop76_0_frame01_7s));
  addr += ROUND_UP(fdvt_kernel_bias_loop76_0_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop76_1_frame01_7s,
    sizeof(fdvt_kernel_bias_loop76_1_frame01_7s));
  addr += ROUND_UP(fdvt_kernel_bias_loop76_1_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop77_0_frame01_7s,
    sizeof(fdvt_kernel_bias_loop77_0_frame01_7s));
  addr += ROUND_UP(fdvt_kernel_bias_loop77_0_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop77_1_frame01_7s,
    sizeof(fdvt_kernel_bias_loop77_1_frame01_7s));
  addr += ROUND_UP(fdvt_kernel_bias_loop77_1_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop78_0_frame01_7s,
    sizeof(fdvt_kernel_bias_loop78_0_frame01_7s));
  addr += ROUND_UP(fdvt_kernel_bias_loop78_0_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop78_1_frame01_7s,
    sizeof(fdvt_kernel_bias_loop78_1_frame01_7s));
  addr += ROUND_UP(fdvt_kernel_bias_loop78_1_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop79_0_frame01_7s,
    sizeof(fdvt_kernel_bias_loop79_0_frame01_7s));
  addr += ROUND_UP(fdvt_kernel_bias_loop79_0_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop79_1_frame01_7s,
    sizeof(fdvt_kernel_bias_loop79_1_frame01_7s));
  addr += ROUND_UP(fdvt_kernel_bias_loop79_1_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop80_0_frame01_7s,
    sizeof(fdvt_kernel_bias_loop80_0_frame01_7s));
  addr += ROUND_UP(fdvt_kernel_bias_loop80_0_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop80_1_frame01_7s,
    sizeof(fdvt_kernel_bias_loop80_1_frame01_7s));
  addr += ROUND_UP(fdvt_kernel_bias_loop80_1_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop81_0_frame01_7s,
    sizeof(fdvt_kernel_bias_loop81_0_frame01_7s));
  addr += ROUND_UP(fdvt_kernel_bias_loop81_0_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop81_1_frame01_7s,
    sizeof(fdvt_kernel_bias_loop81_1_frame01_7s));
  addr += ROUND_UP(fdvt_kernel_bias_loop81_1_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop82_0_frame01_7s,
    sizeof(fdvt_kernel_bias_loop82_0_frame01_7s));
  addr += ROUND_UP(fdvt_kernel_bias_loop82_0_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop82_1_frame01_7s,
    sizeof(fdvt_kernel_bias_loop82_1_frame01_7s));
  addr += ROUND_UP(fdvt_kernel_bias_loop82_1_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop83_0_frame01_7s,
    sizeof(fdvt_kernel_bias_loop83_0_frame01_7s));
  addr += ROUND_UP(fdvt_kernel_bias_loop83_0_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop83_1_frame01_7s,
    sizeof(fdvt_kernel_bias_loop83_1_frame01_7s));
  addr += ROUND_UP(fdvt_kernel_bias_loop83_1_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop84_0_frame01_7s,
    sizeof(fdvt_kernel_bias_loop84_0_frame01_7s));
  addr += ROUND_UP(fdvt_kernel_bias_loop84_0_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop84_1_frame01_7s,
    sizeof(fdvt_kernel_bias_loop84_1_frame01_7s));
  addr += ROUND_UP(fdvt_kernel_bias_loop84_1_frame01_size, AIE_ALIGN);
}

static void fill_aie_attr_kernel(uint8_t* &addr) {
  memcpy(addr, gender_kernel_bias_loop00_0_frame01_7s,
    sizeof(gender_kernel_bias_loop00_0_frame01_7s));
  addr += ROUND_UP(gender_kernel_bias_loop00_0_frame01_size, AIE_ALIGN);

  memcpy(addr, gender_kernel_bias_loop00_1_frame01_7s,
    sizeof(gender_kernel_bias_loop00_1_frame01_7s));
  addr += ROUND_UP(gender_kernel_bias_loop00_1_frame01_size, AIE_ALIGN);

  memcpy(addr, gender_kernel_bias_loop01_0_frame01_7s,
    sizeof(gender_kernel_bias_loop01_0_frame01_7s));
  addr += ROUND_UP(gender_kernel_bias_loop01_0_frame01_size, AIE_ALIGN);

  memcpy(addr, gender_kernel_bias_loop01_1_frame01_7s,
    sizeof(gender_kernel_bias_loop01_1_frame01_7s));
  addr += ROUND_UP(gender_kernel_bias_loop01_1_frame01_size, AIE_ALIGN);

  memcpy(addr, gender_kernel_bias_loop02_0_frame01_7s,
    sizeof(gender_kernel_bias_loop02_0_frame01_7s));
  addr += ROUND_UP(gender_kernel_bias_loop02_0_frame01_size, AIE_ALIGN);

  memcpy(addr, gender_kernel_bias_loop02_1_frame01_7s,
    sizeof(gender_kernel_bias_loop02_1_frame01_7s));
  addr += ROUND_UP(gender_kernel_bias_loop02_1_frame01_size, AIE_ALIGN);

  memcpy(addr, gender_kernel_bias_loop03_0_frame01_7s,
    sizeof(gender_kernel_bias_loop03_0_frame01_7s));
  addr += ROUND_UP(gender_kernel_bias_loop03_0_frame01_size, AIE_ALIGN);

  memcpy(addr, gender_kernel_bias_loop03_1_frame01_7s,
    sizeof(gender_kernel_bias_loop03_1_frame01_7s));
  addr += ROUND_UP(gender_kernel_bias_loop03_1_frame01_size, AIE_ALIGN);

  memcpy(addr, gender_kernel_bias_loop04_0_frame01_7s,
    sizeof(gender_kernel_bias_loop04_0_frame01_7s));
  addr += ROUND_UP(gender_kernel_bias_loop04_0_frame01_size, AIE_ALIGN);

  memcpy(addr, gender_kernel_bias_loop04_1_frame01_7s,
    sizeof(gender_kernel_bias_loop04_1_frame01_7s));
  addr += ROUND_UP(gender_kernel_bias_loop04_1_frame01_size, AIE_ALIGN);

  memcpy(addr, gender_kernel_bias_loop05_0_frame01_7s,
    sizeof(gender_kernel_bias_loop05_0_frame01_7s));
  addr += ROUND_UP(gender_kernel_bias_loop05_0_frame01_size, AIE_ALIGN);

  memcpy(addr, gender_kernel_bias_loop05_1_frame01_7s,
    sizeof(gender_kernel_bias_loop05_1_frame01_7s));
  addr += ROUND_UP(gender_kernel_bias_loop05_1_frame01_size, AIE_ALIGN);

  memcpy(addr, gender_kernel_bias_loop06_0_frame01_7s,
    sizeof(gender_kernel_bias_loop06_0_frame01_7s));
  addr += ROUND_UP(gender_kernel_bias_loop06_0_frame01_size, AIE_ALIGN);

  memcpy(addr, gender_kernel_bias_loop06_1_frame01_7s,
    sizeof(gender_kernel_bias_loop06_1_frame01_7s));
  addr += ROUND_UP(gender_kernel_bias_loop06_1_frame01_size, AIE_ALIGN);

  memcpy(addr, gender_kernel_bias_loop07_0_frame01_7s,
    sizeof(gender_kernel_bias_loop07_0_frame01_7s));
  addr += ROUND_UP(gender_kernel_bias_loop07_0_frame01_size, AIE_ALIGN);

  memcpy(addr, gender_kernel_bias_loop07_1_frame01_7s,
    sizeof(gender_kernel_bias_loop07_1_frame01_7s));
  addr += ROUND_UP(gender_kernel_bias_loop07_1_frame01_size, AIE_ALIGN);

  memcpy(addr, gender_kernel_bias_loop08_0_frame01_7s,
    sizeof(gender_kernel_bias_loop08_0_frame01_7s));
  addr += ROUND_UP(gender_kernel_bias_loop08_0_frame01_size, AIE_ALIGN);

  memcpy(addr, gender_kernel_bias_loop08_1_frame01_7s,
    sizeof(gender_kernel_bias_loop08_1_frame01_7s));
  addr += ROUND_UP(gender_kernel_bias_loop08_1_frame01_size, AIE_ALIGN);

  memcpy(addr, gender_kernel_bias_loop09_0_frame01_7s,
    sizeof(gender_kernel_bias_loop09_0_frame01_7s));
  addr += ROUND_UP(gender_kernel_bias_loop09_0_frame01_size, AIE_ALIGN);

  memcpy(addr, gender_kernel_bias_loop09_1_frame01_7s,
    sizeof(gender_kernel_bias_loop09_1_frame01_7s));
  addr += ROUND_UP(gender_kernel_bias_loop09_1_frame01_size, AIE_ALIGN);

  memcpy(addr, gender_kernel_bias_loop10_0_frame01_7s,
    sizeof(gender_kernel_bias_loop10_0_frame01_7s));
  addr += ROUND_UP(gender_kernel_bias_loop10_0_frame01_size, AIE_ALIGN);

  memcpy(addr, gender_kernel_bias_loop10_1_frame01_7s,
    sizeof(gender_kernel_bias_loop10_1_frame01_7s));
  addr += ROUND_UP(gender_kernel_bias_loop10_1_frame01_size, AIE_ALIGN);

  memcpy(addr, gender_kernel_bias_loop11_0_frame01_7s,
    sizeof(gender_kernel_bias_loop11_0_frame01_7s));
  addr += ROUND_UP(gender_kernel_bias_loop11_0_frame01_size, AIE_ALIGN);

  memcpy(addr, gender_kernel_bias_loop11_1_frame01_7s,
    sizeof(gender_kernel_bias_loop11_1_frame01_7s));
  addr += ROUND_UP(gender_kernel_bias_loop11_1_frame01_size, AIE_ALIGN);

  memcpy(addr, gender_kernel_bias_loop12_0_frame01_7s,
    sizeof(gender_kernel_bias_loop12_0_frame01_7s));
  addr += ROUND_UP(gender_kernel_bias_loop12_0_frame01_size, AIE_ALIGN);

  memcpy(addr, gender_kernel_bias_loop12_1_frame01_7s,
    sizeof(gender_kernel_bias_loop12_1_frame01_7s));
  addr += ROUND_UP(gender_kernel_bias_loop12_1_frame01_size, AIE_ALIGN);

  memcpy(addr, gender_kernel_bias_loop13_0_frame01_7s,
    sizeof(gender_kernel_bias_loop13_0_frame01_7s));
  addr += ROUND_UP(gender_kernel_bias_loop13_0_frame01_size, AIE_ALIGN);

  memcpy(addr, gender_kernel_bias_loop13_1_frame01_7s,
    sizeof(gender_kernel_bias_loop13_1_frame01_7s));
  addr += ROUND_UP(gender_kernel_bias_loop13_1_frame01_size, AIE_ALIGN);

  memcpy(addr, gender_kernel_bias_loop14_0_frame01_7s,
    sizeof(gender_kernel_bias_loop14_0_frame01_7s));
  addr += ROUND_UP(gender_kernel_bias_loop14_0_frame01_size, AIE_ALIGN);

  memcpy(addr, gender_kernel_bias_loop14_1_frame01_7s,
    sizeof(gender_kernel_bias_loop14_1_frame01_7s));
  addr += ROUND_UP(gender_kernel_bias_loop14_1_frame01_size, AIE_ALIGN);

  memcpy(addr, gender_kernel_bias_loop15_0_frame01_7s,
    sizeof(gender_kernel_bias_loop15_0_frame01_7s));
  addr += ROUND_UP(gender_kernel_bias_loop15_0_frame01_size, AIE_ALIGN);

  memcpy(addr, gender_kernel_bias_loop15_1_frame01_7s,
    sizeof(gender_kernel_bias_loop15_1_frame01_7s));
  addr += ROUND_UP(gender_kernel_bias_loop15_1_frame01_size, AIE_ALIGN);

  memcpy(addr, gender_kernel_bias_loop16_0_frame01_7s,
    sizeof(gender_kernel_bias_loop16_0_frame01_7s));
  addr += ROUND_UP(gender_kernel_bias_loop16_0_frame01_size, AIE_ALIGN);

  memcpy(addr, gender_kernel_bias_loop16_1_frame01_7s,
    sizeof(gender_kernel_bias_loop16_1_frame01_7s));
  addr += ROUND_UP(gender_kernel_bias_loop16_1_frame01_size, AIE_ALIGN);

  memcpy(addr, gender_kernel_bias_loop17_0_frame01_7s,
    sizeof(gender_kernel_bias_loop17_0_frame01_7s));
  addr += ROUND_UP(gender_kernel_bias_loop17_0_frame01_size, AIE_ALIGN);

  memcpy(addr, gender_kernel_bias_loop17_1_frame01_7s,
    sizeof(gender_kernel_bias_loop17_1_frame01_7s));
  addr += ROUND_UP(gender_kernel_bias_loop17_1_frame01_size, AIE_ALIGN);

  memcpy(addr, gender_kernel_bias_loop18_0_frame01_7s,
    sizeof(gender_kernel_bias_loop18_0_frame01_7s));
  addr += ROUND_UP(gender_kernel_bias_loop18_0_frame01_size, AIE_ALIGN);

  memcpy(addr, gender_kernel_bias_loop18_1_frame01_7s,
    sizeof(gender_kernel_bias_loop18_1_frame01_7s));
  addr += ROUND_UP(gender_kernel_bias_loop18_1_frame01_size, AIE_ALIGN);

  memcpy(addr, gender_kernel_bias_loop19_0_frame01_7s,
    sizeof(gender_kernel_bias_loop19_0_frame01_7s));
  addr += ROUND_UP(gender_kernel_bias_loop19_0_frame01_size, AIE_ALIGN);

  memcpy(addr, gender_kernel_bias_loop19_1_frame01_7s,
    sizeof(gender_kernel_bias_loop19_1_frame01_7s));
  addr += ROUND_UP(gender_kernel_bias_loop19_1_frame01_size, AIE_ALIGN);

  memcpy(addr, gender_kernel_bias_loop20_0_frame01_7s,
    sizeof(gender_kernel_bias_loop20_0_frame01_7s));
  addr += ROUND_UP(gender_kernel_bias_loop20_0_frame01_size, AIE_ALIGN);

  memcpy(addr, gender_kernel_bias_loop20_1_frame01_7s,
    sizeof(gender_kernel_bias_loop20_1_frame01_7s));
  addr += ROUND_UP(gender_kernel_bias_loop20_1_frame01_size, AIE_ALIGN);

  memcpy(addr, gender_kernel_bias_loop21_0_frame01_7s,
    sizeof(gender_kernel_bias_loop21_0_frame01_7s));
  addr += ROUND_UP(gender_kernel_bias_loop21_0_frame01_size, AIE_ALIGN);

  memcpy(addr, gender_kernel_bias_loop21_1_frame01_7s,
    sizeof(gender_kernel_bias_loop21_1_frame01_7s));
  addr += ROUND_UP(gender_kernel_bias_loop21_1_frame01_size, AIE_ALIGN);

  memcpy(addr, gender_kernel_bias_loop22_0_frame01_7s,
    sizeof(gender_kernel_bias_loop22_0_frame01_7s));
  addr += ROUND_UP(gender_kernel_bias_loop22_0_frame01_size, AIE_ALIGN);

  memcpy(addr, gender_kernel_bias_loop22_1_frame01_7s,
    sizeof(gender_kernel_bias_loop22_1_frame01_7s));
  addr += ROUND_UP(gender_kernel_bias_loop22_1_frame01_size, AIE_ALIGN);

  memcpy(addr, gender_kernel_bias_loop23_0_frame01_7s,
    sizeof(gender_kernel_bias_loop23_0_frame01_7s));
  addr += ROUND_UP(gender_kernel_bias_loop23_0_frame01_size, AIE_ALIGN);

  memcpy(addr, gender_kernel_bias_loop23_1_frame01_7s,
    sizeof(gender_kernel_bias_loop23_1_frame01_7s));
  addr += ROUND_UP(gender_kernel_bias_loop23_1_frame01_size, AIE_ALIGN);

  memcpy(addr, gender_kernel_bias_loop24_0_frame01_7s,
    sizeof(gender_kernel_bias_loop24_0_frame01_7s));
  addr += ROUND_UP(gender_kernel_bias_loop24_0_frame01_size, AIE_ALIGN);

  memcpy(addr, gender_kernel_bias_loop24_1_frame01_7s,
    sizeof(gender_kernel_bias_loop24_1_frame01_7s));
  addr += ROUND_UP(gender_kernel_bias_loop24_1_frame01_size, AIE_ALIGN);

  memcpy(addr, gender_kernel_bias_loop25_0_frame01_7s,
    sizeof(gender_kernel_bias_loop25_0_frame01_7s));
  addr += ROUND_UP(gender_kernel_bias_loop25_0_frame01_size, AIE_ALIGN);

  memcpy(addr, gender_kernel_bias_loop25_1_frame01_7s,
    sizeof(gender_kernel_bias_loop25_1_frame01_7s));
  addr += ROUND_UP(gender_kernel_bias_loop25_1_frame01_size, AIE_ALIGN);
}

static void fill_aie_fldmodel(uint8_t* &addr) {
  /* fld blink weight forest model */
  memcpy(addr, fdvt_fld_blink_weight_forest14_7s,
    sizeof(fdvt_fld_blink_weight_forest14_7s));
  addr += ROUND_UP(fdvt_fld_blink_weight_forest14_size, AIE_ALIGN);

  /* fld fp forest model */
  memcpy(addr, fdvt_fld_fp_forest00_om45_7s,
    sizeof(fdvt_fld_fp_forest00_om45_7s));
  addr += ROUND_UP(fdvt_fld_fp_forest00_om45_size, AIE_ALIGN);

  memcpy(addr, fdvt_fld_fp_forest01_om45_7s,
    sizeof(fdvt_fld_fp_forest01_om45_7s));
  addr += ROUND_UP(fdvt_fld_fp_forest01_om45_size, AIE_ALIGN);

  memcpy(addr, fdvt_fld_fp_forest02_om45_7s,
    sizeof(fdvt_fld_fp_forest02_om45_7s));
  addr += ROUND_UP(fdvt_fld_fp_forest02_om45_size, AIE_ALIGN);

  memcpy(addr, fdvt_fld_fp_forest03_om45_7s,
    sizeof(fdvt_fld_fp_forest03_om45_7s));
  addr += ROUND_UP(fdvt_fld_fp_forest03_om45_size, AIE_ALIGN);

  memcpy(addr, fdvt_fld_fp_forest04_om45_7s,
    sizeof(fdvt_fld_fp_forest04_om45_7s));
  addr += ROUND_UP(fdvt_fld_fp_forest04_om45_size, AIE_ALIGN);

  memcpy(addr, fdvt_fld_fp_forest05_om45_7s,
    sizeof(fdvt_fld_fp_forest05_om45_7s));
  addr += ROUND_UP(fdvt_fld_fp_forest05_om45_size, AIE_ALIGN);

  memcpy(addr, fdvt_fld_fp_forest06_om45_7s,
    sizeof(fdvt_fld_fp_forest06_om45_7s));
  addr += ROUND_UP(fdvt_fld_fp_forest06_om45_size, AIE_ALIGN);

  memcpy(addr, fdvt_fld_fp_forest07_om45_7s,
    sizeof(fdvt_fld_fp_forest07_om45_7s));
  addr += ROUND_UP(fdvt_fld_fp_forest07_om45_size, AIE_ALIGN);

  memcpy(addr, fdvt_fld_fp_forest08_om45_7s,
    sizeof(fdvt_fld_fp_forest08_om45_7s));
  addr += ROUND_UP(fdvt_fld_fp_forest08_om45_size, AIE_ALIGN);

  memcpy(addr, fdvt_fld_fp_forest09_om45_7s,
    sizeof(fdvt_fld_fp_forest09_om45_7s));
  addr += ROUND_UP(fdvt_fld_fp_forest09_om45_size, AIE_ALIGN);

  memcpy(addr, fdvt_fld_fp_forest10_om45_7s,
    sizeof(fdvt_fld_fp_forest10_om45_7s));
  addr += ROUND_UP(fdvt_fld_fp_forest10_om45_size, AIE_ALIGN);

  memcpy(addr, fdvt_fld_fp_forest11_om45_7s,
    sizeof(fdvt_fld_fp_forest11_om45_7s));
  addr += ROUND_UP(fdvt_fld_fp_forest11_om45_size, AIE_ALIGN);

  memcpy(addr, fdvt_fld_fp_forest12_om45_7s,
    sizeof(fdvt_fld_fp_forest12_om45_7s));
  addr += ROUND_UP(fdvt_fld_fp_forest12_om45_size, AIE_ALIGN);

  memcpy(addr, fdvt_fld_fp_forest13_om45_7s,
    sizeof(fdvt_fld_fp_forest13_om45_7s));
  addr += ROUND_UP(fdvt_fld_fp_forest13_om45_size, AIE_ALIGN);

  memcpy(addr, fdvt_fld_fp_forest14_om45_7s,
    sizeof(fdvt_fld_fp_forest14_om45_7s));
  addr += ROUND_UP(fdvt_fld_fp_forest14_om45_size, AIE_ALIGN);

  /* fld leafnode forest model */
  memcpy(addr, fdvt_fld_leafnode_forest00_7s,
    sizeof(fdvt_fld_leafnode_forest00_7s));
  addr += ROUND_UP(fdvt_fld_leafnode_forest00_size, AIE_ALIGN);

  memcpy(addr, fdvt_fld_leafnode_forest01_7s,
    sizeof(fdvt_fld_leafnode_forest01_7s));
  addr += ROUND_UP(fdvt_fld_leafnode_forest01_size, AIE_ALIGN);

  memcpy(addr, fdvt_fld_leafnode_forest02_7s,
    sizeof(fdvt_fld_leafnode_forest02_7s));
  addr += ROUND_UP(fdvt_fld_leafnode_forest02_size, AIE_ALIGN);

  memcpy(addr, fdvt_fld_leafnode_forest03_7s,
    sizeof(fdvt_fld_leafnode_forest03_7s));
  addr += ROUND_UP(fdvt_fld_leafnode_forest03_size, AIE_ALIGN);

  memcpy(addr, fdvt_fld_leafnode_forest04_7s,
    sizeof(fdvt_fld_leafnode_forest04_7s));
  addr += ROUND_UP(fdvt_fld_leafnode_forest04_size, AIE_ALIGN);

  memcpy(addr, fdvt_fld_leafnode_forest05_7s,
    sizeof(fdvt_fld_leafnode_forest05_7s));
  addr += ROUND_UP(fdvt_fld_leafnode_forest05_size, AIE_ALIGN);

  memcpy(addr, fdvt_fld_leafnode_forest06_7s,
    sizeof(fdvt_fld_leafnode_forest06_7s));
  addr += ROUND_UP(fdvt_fld_leafnode_forest06_size, AIE_ALIGN);

  memcpy(addr, fdvt_fld_leafnode_forest07_7s,
    sizeof(fdvt_fld_leafnode_forest07_7s));
  addr += ROUND_UP(fdvt_fld_leafnode_forest07_size, AIE_ALIGN);

  memcpy(addr, fdvt_fld_leafnode_forest08_7s,
    sizeof(fdvt_fld_leafnode_forest08_7s));
  addr += ROUND_UP(fdvt_fld_leafnode_forest08_size, AIE_ALIGN);

  memcpy(addr, fdvt_fld_leafnode_forest09_7s,
    sizeof(fdvt_fld_leafnode_forest09_7s));
  addr += ROUND_UP(fdvt_fld_leafnode_forest09_size, AIE_ALIGN);

  memcpy(addr, fdvt_fld_leafnode_forest10_7s,
    sizeof(fdvt_fld_leafnode_forest10_7s));
  addr += ROUND_UP(fdvt_fld_leafnode_forest10_size, AIE_ALIGN);

  memcpy(addr, fdvt_fld_leafnode_forest11_7s,
    sizeof(fdvt_fld_leafnode_forest11_7s));
  addr += ROUND_UP(fdvt_fld_leafnode_forest11_size, AIE_ALIGN);

  memcpy(addr, fdvt_fld_leafnode_forest12_7s,
    sizeof(fdvt_fld_leafnode_forest12_7s));
  addr += ROUND_UP(fdvt_fld_leafnode_forest12_size, AIE_ALIGN);

  memcpy(addr, fdvt_fld_leafnode_forest13_7s,
    sizeof(fdvt_fld_leafnode_forest13_7s));
  addr += ROUND_UP(fdvt_fld_leafnode_forest13_size, AIE_ALIGN);

  memcpy(addr, fdvt_fld_leafnode_forest14_7s,
    sizeof(fdvt_fld_leafnode_forest14_7s));
  addr += ROUND_UP(fdvt_fld_leafnode_forest14_size, AIE_ALIGN);

  /* fld tree forest cv weight model */
  memcpy(addr, fdvt_fld_tree_forest00_cv_weight_7s,
    sizeof(fdvt_fld_tree_forest00_cv_weight_7s));
  addr += ROUND_UP(fdvt_fld_tree_forest00_cv_weight_size, AIE_ALIGN);

  memcpy(addr, fdvt_fld_tree_forest01_cv_weight_7s,
    sizeof(fdvt_fld_tree_forest01_cv_weight_7s));
  addr += ROUND_UP(fdvt_fld_tree_forest01_cv_weight_size, AIE_ALIGN);

  memcpy(addr, fdvt_fld_tree_forest02_cv_weight_7s,
    sizeof(fdvt_fld_tree_forest02_cv_weight_7s));
  addr += ROUND_UP(fdvt_fld_tree_forest02_cv_weight_size, AIE_ALIGN);

  memcpy(addr, fdvt_fld_tree_forest03_cv_weight_7s,
    sizeof(fdvt_fld_tree_forest03_cv_weight_7s));
  addr += ROUND_UP(fdvt_fld_tree_forest03_cv_weight_size, AIE_ALIGN);

  memcpy(addr, fdvt_fld_tree_forest04_cv_weight_7s,
    sizeof(fdvt_fld_tree_forest04_cv_weight_7s));
  addr += ROUND_UP(fdvt_fld_tree_forest04_cv_weight_size, AIE_ALIGN);

  memcpy(addr, fdvt_fld_tree_forest05_cv_weight_7s,
    sizeof(fdvt_fld_tree_forest05_cv_weight_7s));
  addr += ROUND_UP(fdvt_fld_tree_forest05_cv_weight_size, AIE_ALIGN);

  memcpy(addr, fdvt_fld_tree_forest06_cv_weight_7s,
    sizeof(fdvt_fld_tree_forest06_cv_weight_7s));
  addr += ROUND_UP(fdvt_fld_tree_forest06_cv_weight_size, AIE_ALIGN);

  memcpy(addr, fdvt_fld_tree_forest07_cv_weight_7s,
    sizeof(fdvt_fld_tree_forest07_cv_weight_7s));
  addr += ROUND_UP(fdvt_fld_tree_forest07_cv_weight_size, AIE_ALIGN);

  memcpy(addr, fdvt_fld_tree_forest08_cv_weight_7s,
    sizeof(fdvt_fld_tree_forest08_cv_weight_7s));
  addr += ROUND_UP(fdvt_fld_tree_forest08_cv_weight_size, AIE_ALIGN);

  memcpy(addr, fdvt_fld_tree_forest09_cv_weight_7s,
    sizeof(fdvt_fld_tree_forest09_cv_weight_7s));
  addr += ROUND_UP(fdvt_fld_tree_forest09_cv_weight_size, AIE_ALIGN);

  memcpy(addr, fdvt_fld_tree_forest10_cv_weight_7s,
    sizeof(fdvt_fld_tree_forest10_cv_weight_7s));
  addr += ROUND_UP(fdvt_fld_tree_forest10_cv_weight_size, AIE_ALIGN);

  memcpy(addr, fdvt_fld_tree_forest11_cv_weight_7s,
    sizeof(fdvt_fld_tree_forest11_cv_weight_7s));
  addr += ROUND_UP(fdvt_fld_tree_forest11_cv_weight_size, AIE_ALIGN);

  memcpy(addr, fdvt_fld_tree_forest12_cv_weight_7s,
    sizeof(fdvt_fld_tree_forest12_cv_weight_7s));
  addr += ROUND_UP(fdvt_fld_tree_forest12_cv_weight_size, AIE_ALIGN);

  memcpy(addr, fdvt_fld_tree_forest13_cv_weight_7s,
    sizeof(fdvt_fld_tree_forest13_cv_weight_7s));
  addr += ROUND_UP(fdvt_fld_tree_forest13_cv_weight_size, AIE_ALIGN);

  memcpy(addr, fdvt_fld_tree_forest14_cv_weight_7s,
    sizeof(fdvt_fld_tree_forest14_cv_weight_7s));
  addr += ROUND_UP(fdvt_fld_tree_forest14_cv_weight_size, AIE_ALIGN);

  /* fld tree forest init shape model */
  memcpy(addr, fdvt_fld_tree_forest00_init_shape_7s,
    sizeof(fdvt_fld_tree_forest00_init_shape_7s));
  addr += ROUND_UP(fdvt_fld_tree_forest00_init_shape_size, AIE_ALIGN);

  /* fld tree forest tree node model */
  memcpy(addr, fdvt_fld_tree_forest00_tree_node_7s,
    sizeof(fdvt_fld_tree_forest00_tree_node_7s));
  addr += ROUND_UP(fdvt_fld_tree_forest00_tree_node_size, AIE_ALIGN);

  memcpy(addr, fdvt_fld_tree_forest01_tree_node_7s,
    sizeof(fdvt_fld_tree_forest01_tree_node_7s));
  addr += ROUND_UP(fdvt_fld_tree_forest01_tree_node_size, AIE_ALIGN);

  memcpy(addr, fdvt_fld_tree_forest02_tree_node_7s,
    sizeof(fdvt_fld_tree_forest02_tree_node_7s));
  addr += ROUND_UP(fdvt_fld_tree_forest02_tree_node_size, AIE_ALIGN);

  memcpy(addr, fdvt_fld_tree_forest03_tree_node_7s,
    sizeof(fdvt_fld_tree_forest03_tree_node_7s));
  addr += ROUND_UP(fdvt_fld_tree_forest03_tree_node_size, AIE_ALIGN);

  memcpy(addr, fdvt_fld_tree_forest04_tree_node_7s,
    sizeof(fdvt_fld_tree_forest04_tree_node_7s));
  addr += ROUND_UP(fdvt_fld_tree_forest04_tree_node_size, AIE_ALIGN);

  memcpy(addr, fdvt_fld_tree_forest05_tree_node_7s,
    sizeof(fdvt_fld_tree_forest05_tree_node_7s));
  addr += ROUND_UP(fdvt_fld_tree_forest05_tree_node_size, AIE_ALIGN);

  memcpy(addr, fdvt_fld_tree_forest06_tree_node_7s,
    sizeof(fdvt_fld_tree_forest06_tree_node_7s));
  addr += ROUND_UP(fdvt_fld_tree_forest06_tree_node_size, AIE_ALIGN);

  memcpy(addr, fdvt_fld_tree_forest07_tree_node_7s,
    sizeof(fdvt_fld_tree_forest07_tree_node_7s));
  addr += ROUND_UP(fdvt_fld_tree_forest07_tree_node_size, AIE_ALIGN);

  memcpy(addr, fdvt_fld_tree_forest08_tree_node_7s,
    sizeof(fdvt_fld_tree_forest08_tree_node_7s));
  addr += ROUND_UP(fdvt_fld_tree_forest08_tree_node_size, AIE_ALIGN);

  memcpy(addr, fdvt_fld_tree_forest09_tree_node_7s,
    sizeof(fdvt_fld_tree_forest09_tree_node_7s));
  addr += ROUND_UP(fdvt_fld_tree_forest09_tree_node_size, AIE_ALIGN);

  memcpy(addr, fdvt_fld_tree_forest10_tree_node_7s,
    sizeof(fdvt_fld_tree_forest10_tree_node_7s));
  addr += ROUND_UP(fdvt_fld_tree_forest10_tree_node_size, AIE_ALIGN);

  memcpy(addr, fdvt_fld_tree_forest11_tree_node_7s,
    sizeof(fdvt_fld_tree_forest11_tree_node_7s));
  addr += ROUND_UP(fdvt_fld_tree_forest11_tree_node_size, AIE_ALIGN);

  memcpy(addr, fdvt_fld_tree_forest12_tree_node_7s,
    sizeof(fdvt_fld_tree_forest12_tree_node_7s));
  addr += ROUND_UP(fdvt_fld_tree_forest12_tree_node_size, AIE_ALIGN);

  memcpy(addr, fdvt_fld_tree_forest13_tree_node_7s,
    sizeof(fdvt_fld_tree_forest13_tree_node_7s));
  addr += ROUND_UP(fdvt_fld_tree_forest13_tree_node_size, AIE_ALIGN);

  memcpy(addr, fdvt_fld_tree_forest14_tree_node_7s,
    sizeof(fdvt_fld_tree_forest14_tree_node_7s));
}
#endif

static void fill_aie_config_buffer(uint8_t* &addr) {
#ifdef FD_MODEL_VERSION_2318504
  fill_aie_config_7sp(addr);
#else
  fill_aie_config(addr);
#endif
}

static void fill_aie_fw_buffer(uint8_t* &addr) {
#ifdef FD_MODEL_VERSION_2318504
  fill_aie_fd_kernel_7sp(addr);

  /* follow google coding style: small and focused functions are preferred */
  memcpy(addr, fdvt_kernel_bias_loop85_0_frame01_7sp,
    sizeof(fdvt_kernel_bias_loop85_0_frame01_7sp));
  addr += ROUND_UP(fdvt_kernel_bias_loop85_0_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop85_1_frame01_7sp,
    sizeof(fdvt_kernel_bias_loop85_1_frame01_7sp));
  addr += ROUND_UP(fdvt_kernel_bias_loop85_1_frame01_size, AIE_ALIGN);

  fill_aie_attr_kernel_7sp(addr);
  fill_aie_fldmodel_7sp(addr);
#else
  fill_aie_fd_kernel(addr);

  /* follow google coding style: small and focused functions are preferred */
  memcpy(addr, fdvt_kernel_bias_loop85_0_frame01_7s,
    sizeof(fdvt_kernel_bias_loop85_0_frame01_7s));
  addr += ROUND_UP(fdvt_kernel_bias_loop85_0_frame01_size, AIE_ALIGN);

  memcpy(addr, fdvt_kernel_bias_loop85_1_frame01_7s,
    sizeof(fdvt_kernel_bias_loop85_1_frame01_7s));
  addr += ROUND_UP(fdvt_kernel_bias_loop85_1_frame01_size, AIE_ALIGN);

  fill_aie_attr_kernel(addr);
  fill_aie_fldmodel(addr);
#endif
}

