/*
 * Copyright (C) 2016-2017 Intel Corporation.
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

#ifndef HW_SENSOR_SAL_MGR_V2_0_SAL_NODECONFIG_H_
#define HW_SENSOR_SAL_MGR_V2_0_SAL_NODECONFIG_H_

typedef int ion_user_handle_t;

#include <linux/dma-buf.h>
#include <BufferAllocator/BufferAllocator.h>
#include <BufferAllocator/BufferAllocatorWrapper.h>

#include <memory>
#include <vector>

#include "MtkCameraV4L2API.h"
#include "./SAL_MtkMediaCtrlDef.h"
#include "./SAL_PipeMgrDefs.h"

#define SAL_BUF_NUM 5

#define SAL_WIN_SIZE_X 1600
#define SAL_WIN_SIZE_Y 1200
#define SAL_WIN_SIZE_X_SENSOR 3840 /*imx334*/
#define SAL_WIN_SIZE_Y_SENSOR 2160
#define SAL_WIN_SIZE_X_120FPS_SENSOR 1920 /*imx586*/
#define SAL_WIN_SIZE_Y_120FPS_SENSOR 1080
#define SAL_WIN_SIZE_X_240FPS_SENSOR 1280 /*imx586*/
#define SAL_WIN_SIZE_Y_240FPS_SENSOR 720
#define SAL_WIN_SIZE_X_3EXP_SENSOR 1920 /*imx334*/
#define SAL_WIN_SIZE_Y_3EXP_SENSOR 1076

#define RRZO_CROP_OFFSET 100
#define SZ_1K 1024

#define SAL_RETURN_NO_ERROR 0
#define SAL_RETURN_API_FAIL -1
#define L1_CACHE_BYTES 32

#define v4l2_frame_interval_which(x) x.reserved[0]

struct AMEM_BUF_INFO {
    unsigned int              size;
    int               memID;
    int               ionfd;
    unsigned int*             virtAddr;
    unsigned int*             phyAddr;
    int               bufSecu;
    int               bufCohe;
    int               useNoncache;
    int               ionHandle;
    unsigned int              devNode;
    unsigned int              dmaPort; /*enum ISP_WRDMA_ENUM */
    char                 username[64];
    unsigned int              secHandle;
    AMEM_BUF_INFO(
        unsigned int              _size = 0,
        int               _memID = -1,
        int               _ionfd = 0,
        unsigned int*             _virtAddr = 0,
        unsigned int*             _phyAddr = 0,
        int               _bufSecu = 0,
        int               _bufCohe = 0,
        int               _useNoncache = 1,  // default: non-cache
        int               _ionHandle = -1,
        unsigned int              _devNode = 0,
        unsigned int              _dmaPort = 0,
        unsigned int              _secHandle = 0
        )
    : size(_size)
    , memID(_memID)
    , ionfd(_ionfd)
    , virtAddr(_virtAddr)
    , phyAddr(_phyAddr)
    , bufSecu(_bufSecu)
    , bufCohe(_bufCohe)
    , useNoncache(_useNoncache)
    , ionHandle(_ionHandle)
    , devNode(_devNode)
    , dmaPort(_dmaPort)
    , username {0}
    , secHandle(_secHandle)
    {}
};

struct SALVideoNodeInfo {
  enum v4l2_memory memory_type;
  NodeId nodeId;
  unsigned int subdevId;
  unsigned int width;
  unsigned int height;
  unsigned int stride;
  unsigned int sizeimage;
  unsigned int pixelformat;
  unsigned int channelId;
  int32_t request_fd;
  vector<vector<int>> buffds;
  vector<int> dma_fd;
  vector<V4L2Buffer> bufpool;
  vector<void*> mapped;
  V4L2Format v4l2_format;
  std::shared_ptr<MediaEntity> entity;
  AMEM_BUF_INFO mPrvIMemInfo[SAL_BUF_NUM];
};

static struct SALVideoNodeInfo gSALMainSreamOnlyNodeInfos[] = {
    {
        .memory_type = V4L2_MEMORY_DMABUF,
        .nodeId = NODE_ID_MAIN_STREAM,
        .width = SAL_WIN_SIZE_X,
        .height = SAL_WIN_SIZE_Y,
        .stride = 0,
        .sizeimage = SAL_WIN_SIZE_X * SAL_WIN_SIZE_Y * 3,
        .pixelformat = V4L2_PIX_FMT_MTISP_SGRBG10,
    },
};

static struct SALVideoNodeInfo gSALMainNodeInfos[] = {
    {
        .memory_type = V4L2_MEMORY_DMABUF,
        .nodeId = NODE_ID_SV_MAIN_STREAM,
        .width = SAL_WIN_SIZE_X,
        .height = SAL_WIN_SIZE_Y,
        .stride = 0,
        .sizeimage = SAL_WIN_SIZE_X * SAL_WIN_SIZE_Y,
        .pixelformat = V4L2_PIX_FMT_SGRBG14,
    }
};
static struct SALVideoNodeInfo gSALMainNodewithSensorInfos[] = {
    {
        .memory_type = V4L2_MEMORY_DMABUF,
        .nodeId = NODE_ID_SV_MAIN_STREAM,
        .width = SAL_WIN_SIZE_X_SENSOR,
        .height = SAL_WIN_SIZE_Y_SENSOR,
        .stride = 0,
        .sizeimage = SAL_WIN_SIZE_X_SENSOR * SAL_WIN_SIZE_Y_SENSOR,
        .pixelformat = V4L2_PIX_FMT_SGRBG10,
    },
};
static struct SALVideoNodeInfo gSALMainNodewith120fpsSensorInfos[] = {
    {
        .memory_type = V4L2_MEMORY_DMABUF,
        .nodeId = NODE_ID_META_STATS_CFG,
        .sizeimage = 200 * SZ_1K,
        .pixelformat = V4L2_META_FMT_MTISP_PARAMS,
    },
    {
        .memory_type = V4L2_MEMORY_DMABUF,
        .nodeId = NODE_ID_META_STATS_0,
        .sizeimage = 900 * SZ_1K,
        .pixelformat = V4L2_META_FMT_MTISP_3A,
    },
#if 0
    {
        .memory_type = V4L2_MEMORY_DMABUF,
        .nodeId = NODE_ID_META_STATS_1,
        .sizeimage = 900 * SZ_1K,
        .pixelformat = V4L2_META_FMT_MTISP_AF,
    },
    {
            .memory_type = V4L2_MEMORY_DMABUF,
            .nodeId = NODE_ID_META_STATS_2,
            .sizeimage = 700 * SZ_1K,
            .pixelformat = V4L2_META_FMT_MTISP_LCS,
    },
#endif
    {
        .memory_type = V4L2_MEMORY_DMABUF,
        .nodeId = NODE_ID_MAIN_STREAM,
        .width = SAL_WIN_SIZE_X_120FPS_SENSOR,
        .height = SAL_WIN_SIZE_Y_120FPS_SENSOR,
        .stride = 0,
        .sizeimage = SAL_WIN_SIZE_X_120FPS_SENSOR *
                     SAL_WIN_SIZE_Y_120FPS_SENSOR * 3 * 4,
        .pixelformat = V4L2_PIX_FMT_MTISP_SBGGR10,
    },
};
static struct SALVideoNodeInfo gSALMainNodewith240fpsSensorInfos[] = {
    {
        .memory_type = V4L2_MEMORY_DMABUF,
        .nodeId = NODE_ID_META_STATS_CFG,
        .sizeimage = 200 * SZ_1K,
        .pixelformat = V4L2_META_FMT_MTISP_PARAMS,
    },
    {
        .memory_type = V4L2_MEMORY_DMABUF,
        .nodeId = NODE_ID_META_STATS_0,
        .sizeimage = 900 * SZ_1K,
        .pixelformat = V4L2_META_FMT_MTISP_3A,
    },
    #if 0
    {
        .memory_type = V4L2_MEMORY_DMABUF,
        .nodeId = NODE_ID_META_STATS_1,
        .sizeimage = 900 * SZ_1K,
        .pixelformat = V4L2_META_FMT_MTISP_AF,
    },
    {
            .memory_type = V4L2_MEMORY_DMABUF,
            .nodeId = NODE_ID_META_STATS_2,
            .sizeimage = 700 * SZ_1K,
            .pixelformat = V4L2_META_FMT_MTISP_LCS,
    },
    #endif
    {
        .memory_type = V4L2_MEMORY_DMABUF,
        .nodeId = NODE_ID_MAIN_STREAM,
        .width = SAL_WIN_SIZE_X_240FPS_SENSOR,
        .height = SAL_WIN_SIZE_Y_240FPS_SENSOR,
        .stride = 0,
        .sizeimage = SAL_WIN_SIZE_X_240FPS_SENSOR *
                     SAL_WIN_SIZE_Y_240FPS_SENSOR * 3 * 8,
        .pixelformat = V4L2_PIX_FMT_MTISP_SBGGR10,
    },
};

static struct SALVideoNodeInfo gSALMainNodewith3ExpSensorInfos[] = {
    {
        .memory_type = V4L2_MEMORY_DMABUF,
        .nodeId = NODE_ID_META_STATS_CFG,
        .sizeimage = 200 * SZ_1K,
        .pixelformat = V4L2_META_FMT_MTISP_PARAMS,
    },
    {
        .memory_type = V4L2_MEMORY_DMABUF,
        .nodeId = NODE_ID_META_STATS_0,
        .sizeimage = 900 * SZ_1K,
        .pixelformat = V4L2_META_FMT_MTISP_3A,
    },
    #if 0
    {
        .memory_type = V4L2_MEMORY_DMABUF,
        .nodeId = NODE_ID_META_STATS_1,
        .sizeimage = 900 * SZ_1K,
        .pixelformat = V4L2_META_FMT_MTISP_AF,
    },
    {
            .memory_type = V4L2_MEMORY_DMABUF,
            .nodeId = NODE_ID_META_STATS_2,
            .sizeimage = 700 * SZ_1K,
            .pixelformat = V4L2_META_FMT_MTISP_LCS,
    },
    #endif
    {
        .memory_type = V4L2_MEMORY_DMABUF,
        .nodeId = NODE_ID_MAIN_STREAM,
        .width = SAL_WIN_SIZE_X_3EXP_SENSOR,
        .height = SAL_WIN_SIZE_Y_3EXP_SENSOR,
        .stride = 0,
        .sizeimage = SAL_WIN_SIZE_X_3EXP_SENSOR *
                     SAL_WIN_SIZE_Y_3EXP_SENSOR * 3 * 3,
        .pixelformat = V4L2_PIX_FMT_MTISP_SBGGR10,
    },
};

// videoNodes config
static struct SALVideoNodeInfo gSALSubNodeInfos[] = {
    {
        .memory_type = V4L2_MEMORY_DMABUF,
        .nodeId = NODE_ID_META_STATS_CFG,
        .sizeimage = 200 * SZ_1K,
        .pixelformat = V4L2_META_FMT_MTISP_PARAMS,
    },
    {
        .memory_type = V4L2_MEMORY_DMABUF,
        .nodeId = NODE_ID_META_STATS_0,
        .sizeimage = 900 * SZ_1K,
        .pixelformat = V4L2_META_FMT_MTISP_3A,
    },
    {
        .memory_type = V4L2_MEMORY_DMABUF,
        .nodeId = NODE_ID_META_STATS_1,
        .sizeimage = 900 * SZ_1K,
        .pixelformat = V4L2_META_FMT_MTISP_AF,
    },
    /*
        {
            .memory_type = V4L2_MEMORY_DMABUF,
            .nodeId = NODE_ID_META_STATS_2,
            .sizeimage = 800 * SZ_1K,
            .pixelformat = V4L2_META_FMT_MTISP_LCS,
        },
    */
    {
        .memory_type = V4L2_MEMORY_DMABUF,
        .nodeId = NODE_ID_MAIN_STREAM,
        .width = SAL_WIN_SIZE_X,
        .height = SAL_WIN_SIZE_Y,
        .stride = 0,
        .sizeimage = SAL_WIN_SIZE_X * SAL_WIN_SIZE_Y * 3,
        .pixelformat = V4L2_PIX_FMT_MTISP_SGRBG10,
    },
};

#endif  // HW_SENSOR_SAL_MGR_V2_0_SAL_NODECONFIG_H_
