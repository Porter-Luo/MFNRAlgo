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

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <unistd.h>

#include <assert.h>
#include <errno.h>
#include <fcntl.h>
#include <getopt.h>
#include <poll.h>
#include <condition_variable>
#include <mutex>

#include "../../../../../hw/aie/2.0/hardware/v4l2/cam_fdvt_v4l2.h"
#include "../../stream/log.h"

#ifdef LOG_TAG
#undef LOG_TAG
#endif
#define LOG_TAG "AIE_V"

#undef DBG_LOG_TAG /* Decide a Log TAG for current file. */
#define DBG_LOG_TAG LOG_TAG

#define CLEAR(x) memset(&(x), 0, sizeof(x))

#define MY_LOGV(fmt, arg...) BASE_LOG_INF(fmt, ##arg)
#define MY_LOGD(fmt, arg...) BASE_LOG_INF(fmt, ##arg)
#define MY_LOGI(fmt, arg...) BASE_LOG_INF(fmt, ##arg)
#define MY_LOGW(fmt, arg...) BASE_LOG_INF(fmt, ##arg)
#define MY_LOGE(fmt, arg...) BASE_LOG_INF(fmt, ##arg)
#define MY_LOGA(fmt, arg...) BASE_LOG_INF(fmt, ##arg)
#define MY_LOGF(fmt, arg...) BASE_LOG_INF(fmt, ##arg)

/******************************************************************************
 *
 *****************************************************************************/
//-------------------------------------------//
//  Global face detection related parameter  //
//-------------------------------------------//
#define MTK_V4L2_FMT_NOT_SUPPORT 0
#define MAX_SCAN_DEV_COUNT 32

#define V4L2_CID_MTK_FD_INIT (V4L2_CID_USER_MTK_FD_BASE + 1)
#define V4L2_CID_MTK_FD_PARAM (V4L2_CID_USER_MTK_FD_BASE + 2)

#define MAX_V4L2_CONTROL 2
#define MAX_OUTPUT_BUFFER_NUM 5

#define MEDIA_FD_DEVICE_MODEL "mtk-aie-5.2"
#define MEDIA_FD_ENITY_NAME "mtk-aie-5.2-source"

/******************************************************************************
 *
 ******************************************************************************/
static std::mutex g_FDInitMutex;
static bool g_IsFirstEnque = true;
static int g_UserCount = 0;
static int g_enqframeIdx = 0;
static int g_deqframeIdx = 0;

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
  int media_ctrl_fd;
  int req_fd;
  int req_fd_array[MAX_OUTPUT_BUFFER_NUM];
};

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
static int open_device(char* dev_name);
static int queue_buf(int fd, unsigned int buf_type, int index);
static int queue_dma_buf(int fd,
                         unsigned int buf_type,
                         int index,
                         int size0,
                         int size1,
                         int req_fd,
                         int dma_fd0,
                         int dma_fd1,
                         int plane_num);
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
static int setup_init_data(int fd, FdDrv_init_struct* FdDrv_init);
static int setup_meta_data(int fd, FdDrv_input_struct* FdDrv_input);
static int poll_buf(int v4lfd);
static int dequeue_dma_buf(int fd,
                           unsigned buf_type,
                           v4l2_memory mem_type,
                           int plane_num);
static int dequeue_buf(int fd, unsigned buf_type, v4l2_memory mem_type);
static int open_fdvt_media_entities();
static unsigned int get_v4l2_image_format(unsigned char fmt);

/******************************************************************************
 * FDVT Function
 *****************************************************************************/

int FDVT_OpenDriver(FdDrv_init_struct* FdDrv_init) {
  std::lock_guard<std::mutex> lock(g_FDInitMutex);

  if (g_UserCount == 0) {
    MY_LOGI("FDVT_Init, HW FD Open CLK");
    g_fdvt_ctx.node.bufs[0] = g_fdvt_ctx.node.bufs[1] = nullptr;
    g_fdvt_ctx.node.fd = g_fdvt_ctx.req_fd = g_fdvt_ctx.media_ctrl_fd = -1;

    for (int i = 0; i < MAX_OUTPUT_BUFFER_NUM; i++)
      g_fdvt_ctx.req_fd_array[i] = -1;

    int ret = open_fdvt_media_entities();
    if (S_Detection_OK != ret) {
      MY_LOGE("FDVT_IOCTL_OpenDriver failed");
      return E_Detection_Driver_Fail;
    }

    ret = setup_init_data(g_fdvt_ctx.node.fd, FdDrv_init);
    if (S_Detection_OK != ret) {
      MY_LOGE("setupt init data failed");
      return E_Detection_Driver_Fail;
    }
  } else if (g_UserCount < 0) {
    MY_LOGE("FDVT UserCount(%d) < 0", g_UserCount);
    return E_Detection_Driver_Fail;
  }
  ++g_UserCount;

  return g_UserCount;
}

void FDVT_Close_Driver() {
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

  if (g_fdvt_ctx.media_ctrl_fd > 0) {
    close_device(&g_fdvt_ctx.media_ctrl_fd);
    g_fdvt_ctx.media_ctrl_fd = -1;
  }

  g_IsFirstEnque = true;
}

int FDVT_CloseDriver() {
  std::lock_guard<std::mutex> lock(g_FDInitMutex);

  --g_UserCount;
  if (g_UserCount == 0) {
    MY_LOGI("FDVT_Uninit, HW FD Close CLK");
    FDVT_Close_Driver();
  }

  return g_UserCount;
}

int FDVT_Stream_On(FdDrv_input_struct* FdDrv_input) {
  struct v4l2_format v4l2_fmt_in;
  int meta_out_buf_cnt = 0;
  int ret;

  g_fdvt_ctx.in_port_info.fmt = get_v4l2_image_format(FdDrv_input->src_img_fmt);

  MY_LOGD("img fmt: %d, v4l2 img fmt: 0x%x", FdDrv_input->src_img_fmt,
          g_fdvt_ctx.in_port_info.fmt);

  g_fdvt_ctx.in_port_info.width = FdDrv_input->src_img_width;
  g_fdvt_ctx.in_port_info.height = FdDrv_input->src_img_height;
  g_fdvt_ctx.in_port_info.stride = FdDrv_input->src_img_stride;

  ret = set_img_format(g_fdvt_ctx.node.fd, &v4l2_fmt_in,
                 V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE, g_fdvt_ctx.in_port_info.fmt,
                 g_fdvt_ctx.in_port_info.width, g_fdvt_ctx.in_port_info.height,
                 g_fdvt_ctx.in_port_info.stride);
  if (ret) {
    MY_LOGE("set_img_format fail");
    return ret;
  }

  request_buffers(g_fdvt_ctx.node.fd, V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE,
                  MAX_OUTPUT_BUFFER_NUM, V4L2_MEMORY_DMABUF);

  meta_out_buf_cnt =
      request_buffers(g_fdvt_ctx.node.fd, V4L2_BUF_TYPE_META_CAPTURE,
                      MAX_OUTPUT_BUFFER_NUM, V4L2_MEMORY_MMAP);

  query_map_buffer(g_fdvt_ctx.node.fd, meta_out_buf_cnt,
                   &g_fdvt_ctx.node.bufs[1],
                   &g_fdvt_ctx.node.bufs_mapped_cnt[1],
                   V4L2_BUF_TYPE_META_CAPTURE, V4L2_MEMORY_MMAP);
  if (ret) {
    MY_LOGE("query_map_buffer fail");
    return ret;
  }

  ret = stream_on(g_fdvt_ctx.node.fd, V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE);
  if (ret) {
    MY_LOGE("stream_on: outupt fail");
    return ret;
  }
  ret = stream_on(g_fdvt_ctx.node.fd, V4L2_BUF_TYPE_META_CAPTURE);
  if (ret) {
    MY_LOGE("stream_on: capture fail");
    return ret;
  }

  for (int i = 0; i < MAX_OUTPUT_BUFFER_NUM; i++) {
    ret = xioctl(g_fdvt_ctx.media_ctrl_fd, MEDIA_IOC_REQUEST_ALLOC,
           &g_fdvt_ctx.req_fd_array[i]);
    if (ret) {
        MY_LOGD("MEDIA_IOC_REQUEST_ALLOC fail");
        return ret;
    }
    MY_LOGD("req_fd: 0x%x", g_fdvt_ctx.req_fd_array[i]);
  }

  return ret;
}

int FDVT_Enque(FdDrv_input_struct* FdDrv_input) {
  struct v4l2_format v4l2_fmt_in;
  int ret;

  MY_LOGD("FDVT Enque Start");

  if (g_IsFirstEnque) {
    ret = FDVT_Stream_On(FdDrv_input);
    if (ret)
        return ret;
    g_IsFirstEnque = false;
  }

  ret = get_img_format(
      g_fdvt_ctx.node.fd, &v4l2_fmt_in, V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE,
      g_fdvt_ctx.in_port_info.fmt, g_fdvt_ctx.in_port_info.width,
      g_fdvt_ctx.in_port_info.height);
  if (ret)
    return ret;

  ret = setup_meta_data(g_fdvt_ctx.node.fd, FdDrv_input);
  if (ret)
    return ret;

  ret = queue_dma_buf(
      g_fdvt_ctx.node.fd, V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE, g_enqframeIdx,
      v4l2_fmt_in.fmt.pix_mp.plane_fmt[0].sizeimage,
      v4l2_fmt_in.fmt.pix_mp.plane_fmt[1].sizeimage,
      g_fdvt_ctx.req_fd_array[g_enqframeIdx], FdDrv_input->plane0Fd,
      FdDrv_input->plane1Fd, v4l2_fmt_in.fmt.pix_mp.num_planes);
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

  MY_LOGD("FDVT Enque End");
  return 0;
}

int FDVT_Deque(FdDrv_output_struct** pFdDrv_output) {
  int ret;
  struct v4l2_format v4l2_fmt_in;

  MY_LOGD("FDVT Deque Start");

  ret = get_img_format(
      g_fdvt_ctx.node.fd, &v4l2_fmt_in, V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE,
      g_fdvt_ctx.in_port_info.fmt, g_fdvt_ctx.in_port_info.width,
      g_fdvt_ctx.in_port_info.height);
  if (ret)
    return ret;

  ret = dequeue_dma_buf(g_fdvt_ctx.node.fd, V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE,
                        V4L2_MEMORY_DMABUF, v4l2_fmt_in.fmt.pix_mp.num_planes);
  if (ret)
    return ret;

  ret = dequeue_buf(g_fdvt_ctx.node.fd, V4L2_BUF_TYPE_META_CAPTURE,
                    V4L2_MEMORY_MMAP);
  if (ret)
    return ret;

  *pFdDrv_output =
      reinterpret_cast<FdDrv_output_struct*>(
      g_fdvt_ctx.node.bufs[1][g_deqframeIdx].start);

  ret = xioctl(g_fdvt_ctx.req_fd_array[g_deqframeIdx], MEDIA_REQUEST_IOC_REINIT,
               NULL);
  if (ret) {
    MY_LOGE("media request ioctl fail: %d, %d",
            g_fdvt_ctx.req_fd_array[g_deqframeIdx], ret);
    return ret;
  }

  g_deqframeIdx = (g_deqframeIdx + 1) % MAX_OUTPUT_BUFFER_NUM;

  return 0;
}

int FDVT_Poll() {
  int ret = 0;

  ret = poll_buf(g_fdvt_ctx.node.fd);
  if (ret == 0)
    MY_LOGE("FDVT_Poll timeout: %d", ret);
  else if (ret < 0)
    MY_LOGE("FDVT_Poll error: %d", ret);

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

static int open_device(char* dev_name) {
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
                         int plane_num) {
  struct v4l2_buffer buf;
  struct v4l2_plane planes[2];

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

    buf.length = plane_num;
  }

  if (xioctl(fd, VIDIOC_QBUF, &buf)) {
    MY_LOGE("Failed to queue dma buf:");
    MY_LOGE("req_fd:%d dma_fd0:%d, dma_fd1:%d, size0: %d, size1: %d", req_fd,
            dma_fd0, dma_fd1, size0, size1);
    return -1;
  }
  MY_LOGD("VIDIOC_DMA_QBUF Done");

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

  xioctl(fd, VIDIOC_STREAMOFF, &type);
  MY_LOGD("VIDIOC_STREAMOFF (fd:%x) success, buf type(%d)", fd, buf_type);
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
  for (i = 0; i < req_count; i++) {
    struct v4l2_buffer buf;
    /* Currently only support 1 plane */
    const int plane_idx = 0;
    struct v4l2_plane planes[1];
    int buf_len = buf.length;
    int offset = 0;
    CLEAR(buf);
    CLEAR(planes);
    buf.type = buf_type;
    buf.memory = mem_type;
    buf.index = i;
    // query image buffer
    if (V4L2_TYPE_IS_MULTIPLANAR(buf_type)) {
      buf.m.planes = planes;
      buf.length = 1;
    }
    MY_LOGD("Query buf: fd(%d), buf_type(%d), buf_len(%d)", fd, buf.type,
            buf.length);
    if (buf.m.planes != NULL) {
      MY_LOGD("plane buf_len(%d)", buf.m.planes[plane_idx].length);
    }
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

static int setup_init_data(int fd, FdDrv_init_struct* FdDrv_init) {
  struct v4l2_ext_control ctrl[MAX_V4L2_CONTROL];
  struct v4l2_ext_controls ctrls;
  int ret;

  CLEAR(ctrl);
  CLEAR(ctrls);

  ctrl[0].id = V4L2_CID_MTK_FD_INIT;
  ctrl[0].size = 5 * sizeof(unsigned int); /* sizeof(FdDrv_init_struct); */
  ctrl[0].p_u32 = reinterpret_cast<__u32*>(FdDrv_init);

  ctrls.ctrl_class = V4L2_CTRL_ID2CLASS(ctrl[0].id);
  ctrls.count = 1;
  ctrls.controls = &ctrl[0];
  ctrls.which = V4L2_CTRL_WHICH_CUR_VAL;

  ret = xioctl(fd, VIDIOC_S_EXT_CTRLS, &ctrls);
  if (ret < 0)
    MY_LOGE("Unable to set init control");

  return ret;
}

static int setup_meta_data(int fd, FdDrv_input_struct* FdDrv_input) {
  struct v4l2_ext_control ctrl[MAX_V4L2_CONTROL];
  struct v4l2_ext_controls ctrls;
  int ret;

  CLEAR(ctrl);
  CLEAR(ctrls);

  ctrl[1].id = V4L2_CID_MTK_FD_PARAM;
  ctrl[1].size = 16 * sizeof(unsigned int);
  ctrl[1].p_u32 = reinterpret_cast<__u32*>(FdDrv_input);

  ctrls.ctrl_class = V4L2_CTRL_ID2CLASS(ctrl[1].id);
  ctrls.count = 1;
  ctrls.request_fd = g_fdvt_ctx.req_fd_array[g_enqframeIdx];

  ctrls.controls = &ctrl[1];
  ctrls.which = V4L2_CTRL_WHICH_REQUEST_VAL;

  ret = xioctl(fd, VIDIOC_S_EXT_CTRLS, &ctrls);
  if (ret < 0)
    MY_LOGE("Unable to set meta control");

  return ret;
}

static int poll_buf(int v4lfd) {
  int ret = 0;
#if 0  // !@# Test
  struct pollfd fds[] = {
      {.fd = v4lfd, .events = POLLIN | POLLOUT},
  };
#else
  struct pollfd fds[] = {
      {.fd = v4lfd, .events = POLLIN},
  };
#endif
  /* only listen 1 fd in this test */
  while ((ret = poll(fds, 1, 5000)) > 0) {
    if (fds[0].revents & POLLIN) {
      MY_LOGD("poll got POLLIN event from FD:0x%llx, revents:0x%llx",
              (uint64_t)v4lfd, (uint64_t)fds[0].revents);
      break;
    }
    if (fds[0].revents & POLLOUT) {
      MY_LOGD("poll got POLLOUT event from FD:0x%llx, revents:0x%llx",
              (uint64_t)v4lfd, (uint64_t)fds[0].revents);
      break;
    }
  }
  if (ret == 0) {
    MY_LOGE("poll timeout for POLLIN event from FD:%llx, revents%llx",
            (uint64_t)v4lfd, (uint64_t)fds[0].revents);
    perror("-poll");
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
  int ret = 0;
  char device_namee[MATCH_NAME_STR_SIZE_MAX];
  char sys_namee[MATCH_NAME_STR_SIZE_MAX];
  char* lastSlash;
  bool found_media_device = false;
  struct media_device_info info;
  struct media_entity_desc entity;
  for (index = 0; index < MAX_SCAN_DEV_COUNT; index++) {
    snprintf(device_namee, sizeof(device_namee), "/dev/media%d", index);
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
        snprintf(device_namee, sizeof(device_namee), "/sys/dev/char/%d:%d",
                 entity.dev.major, entity.dev.minor);

        MY_LOGD("entity is found:%s", device_namee);

        ret = readlink(device_namee, sys_namee, sizeof(sys_namee));
        if (ret < 0) {
          MY_LOGD("readlink fail, device_name:%s", device_namee);
          break;
        }

        lastSlash = strrchr(sys_namee, '/');
        snprintf(device_namee, sizeof(device_namee), "/dev/%s", lastSlash + 1);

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
  unsigned int v4l2_img_fmt[9] = {
      MTK_V4L2_FMT_NOT_SUPPORT, V4L2_PIX_FMT_NV16M, V4L2_PIX_FMT_NV61M,
      V4L2_PIX_FMT_YUYV,        V4L2_PIX_FMT_YVYU,  V4L2_PIX_FMT_UYVY,
      V4L2_PIX_FMT_VYUY,        V4L2_PIX_FMT_GREY,  V4L2_PIX_FMT_NV12M};

  return v4l2_img_fmt[fmt % 9];
}
