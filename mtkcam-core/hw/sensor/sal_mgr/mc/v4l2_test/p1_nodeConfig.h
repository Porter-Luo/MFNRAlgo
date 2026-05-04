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

#ifndef HW_SENSOR_SAL_MGR_MC_V4L2_TEST_P1_NODECONFIG_H_
#define HW_SENSOR_SAL_MGR_MC_V4L2_TEST_P1_NODECONFIG_H_

#include <memory>
#include <vector>

#include "MtkMediaCtrlDef.h"

#define P1_WIN_SIZE_X 2592
#define P1_WIN_SIZE_Y 1944
#define P1_WIN_SIZE_X_SENSOR 3840 /*imx334*/
#define P1_WIN_SIZE_Y_SENSOR 2160
#define P1_WIN_SIZE_X_120FPS_SENSOR 1920 /*imx586*/
#define P1_WIN_SIZE_Y_120FPS_SENSOR 1080
#define P1_WIN_SIZE_X_240FPS_SENSOR 1280 /*imx586*/
#define P1_WIN_SIZE_Y_240FPS_SENSOR 720
#define P1_WIN_SIZE_X_3EXP_SENSOR 1920 /*imx334*/
#define P1_WIN_SIZE_Y_3EXP_SENSOR 1076

#define RRZO_CROP_OFFSET 100
#define SZ_1K 1024

struct p1VideoNodeInfo {
  enum v4l2_memory memory_type;
  NodeId nodeId;
  unsigned int width;
  unsigned int height;
  unsigned int stride;
  unsigned int sizeimage;
  unsigned int pixelformat;
  struct {
    int32_t left;
    int32_t top;
    int32_t width;
    int32_t height;
  } crop;
  int32_t request_fd;
  vector<vector<int>> buffds;
  vector<int> dma_fd;
  vector<V4L2Buffer> bufpool;
  vector<void*> mapped;
  V4L2Format v4l2_format;
  std::shared_ptr<MediaEntity> entity;
};

static struct p1VideoNodeInfo gP1MainSreamOnlyNodeInfos[] = {
    {
        .memory_type = V4L2_MEMORY_DMABUF,
        .nodeId = NODE_ID_MAIN_STREAM,
        .width = P1_WIN_SIZE_X,
        .height = P1_WIN_SIZE_Y,
        .stride = 0,
        .sizeimage = P1_WIN_SIZE_X * P1_WIN_SIZE_Y * 3,
        .pixelformat = V4L2_PIX_FMT_MTISP_SGRBG10,
    },
};

static struct p1VideoNodeInfo gP1MainNodeInfos[] = {
#if 1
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
#endif
    /*
        {
            .memory_type = V4L2_MEMORY_DMABUF,
            .nodeId = NODE_ID_META_STATS_2,
            .sizeimage = 700 * SZ_1K,
            .pixelformat = V4L2_META_FMT_MTISP_LCS,
        },
    */
    {
        .memory_type = V4L2_MEMORY_DMABUF,
        .nodeId = NODE_ID_MAIN_STREAM,
        .width = P1_WIN_SIZE_X,
        .height = P1_WIN_SIZE_Y,
        .stride = 0,
        .sizeimage = P1_WIN_SIZE_X * P1_WIN_SIZE_Y * 3,
        .pixelformat = V4L2_PIX_FMT_MTISP_SGRBG10,
    },
#if 0
    {
        .memory_type = V4L2_MEMORY_DMABUF,
        .nodeId = NODE_ID_YUVO_1,
        .width = P1_WIN_SIZE_X,
        .height = P1_WIN_SIZE_Y,
        .stride = 800,
        .sizeimage = P1_WIN_SIZE_X * P1_WIN_SIZE_Y * 3,
        .pixelformat = V4L2_PIX_FMT_NV12,
#if 0
        .crop = {
                .left = 0,
                .top = 0,
                .width = P1_WIN_SIZE_X,
                .height = P1_WIN_SIZE_Y,
            },
#endif
    },
#endif
    /*
        {
            .memory_type = V4L2_MEMORY_DMABUF,
            .nodeId = NODE_ID_RZH1N2TO_1,
            .width = (P1_WIN_SIZE_X - 2 * RRZO_CROP_OFFSET) / 8,
            .height = (P1_WIN_SIZE_Y - 2 * RRZO_CROP_OFFSET) / 8,
            .stride = 500,
            .sizeimage = P1_WIN_SIZE_X * P1_WIN_SIZE_Y * 3,
            .pixelformat = V4L2_PIX_FMT_NV16,
            .crop =
                {
                    .left = RRZO_CROP_OFFSET,
                    .top = RRZO_CROP_OFFSET,
                    .width = P1_WIN_SIZE_X - 2 * RRZO_CROP_OFFSET,
                    .height = P1_WIN_SIZE_Y - 2 * RRZO_CROP_OFFSET,
                },
        },
    */
};
static struct p1VideoNodeInfo gP1MainNodewithSensorInfos[] = {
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
        .width = P1_WIN_SIZE_X_SENSOR,
        .height = P1_WIN_SIZE_Y_SENSOR,
        .stride = 0,
        .sizeimage = P1_WIN_SIZE_X_SENSOR * P1_WIN_SIZE_Y_SENSOR * 3,
        .pixelformat = V4L2_PIX_FMT_MTISP_SBGGR10,
    },
    {
        .memory_type = V4L2_MEMORY_DMABUF,
        .nodeId = NODE_ID_YUVO_1,
        .width = P1_WIN_SIZE_X_SENSOR,
        .height = P1_WIN_SIZE_Y_SENSOR,
        .stride = 800,
        .sizeimage = P1_WIN_SIZE_X_SENSOR * P1_WIN_SIZE_Y_SENSOR * 3,
        .pixelformat = V4L2_PIX_FMT_NV12,
        .crop = {
                .left = 0,
                .top = 0,
                .width = P1_WIN_SIZE_X_SENSOR,
                .height = P1_WIN_SIZE_Y_SENSOR,
            },
    },
};
static struct p1VideoNodeInfo gP1MainNodewith120fpsSensorInfos[] = {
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
        .width = P1_WIN_SIZE_X_120FPS_SENSOR,
        .height = P1_WIN_SIZE_Y_120FPS_SENSOR,
        .stride = 0,
        .sizeimage = P1_WIN_SIZE_X_120FPS_SENSOR *
                     P1_WIN_SIZE_Y_120FPS_SENSOR * 3 * 4,
        .pixelformat = V4L2_PIX_FMT_MTISP_SBGGR10,
    },
    {
        .memory_type = V4L2_MEMORY_DMABUF,
        .nodeId = NODE_ID_YUVO_1,
        .width = P1_WIN_SIZE_X_120FPS_SENSOR,
        .height = P1_WIN_SIZE_Y_120FPS_SENSOR,
        .stride = 800,
        .sizeimage = P1_WIN_SIZE_X_120FPS_SENSOR *
                     P1_WIN_SIZE_Y_120FPS_SENSOR * 3 * 4,
        .pixelformat = V4L2_PIX_FMT_NV12,
        .crop = {
                .left = 0,
                .top = 0,
                .width = P1_WIN_SIZE_X_120FPS_SENSOR,
                .height = P1_WIN_SIZE_Y_120FPS_SENSOR,
            },
    },
};
static struct p1VideoNodeInfo gP1MainNodewith240fpsSensorInfos[] = {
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
        .width = P1_WIN_SIZE_X_240FPS_SENSOR,
        .height = P1_WIN_SIZE_Y_240FPS_SENSOR,
        .stride = 0,
        .sizeimage = P1_WIN_SIZE_X_240FPS_SENSOR *
                     P1_WIN_SIZE_Y_240FPS_SENSOR * 3 * 8,
        .pixelformat = V4L2_PIX_FMT_MTISP_SBGGR10,
    },
    {
        .memory_type = V4L2_MEMORY_DMABUF,
        .nodeId = NODE_ID_YUVO_1,
        .width = P1_WIN_SIZE_X_240FPS_SENSOR,
        .height = P1_WIN_SIZE_Y_240FPS_SENSOR,
        .stride = 800,
        .sizeimage = P1_WIN_SIZE_X_240FPS_SENSOR *
                     P1_WIN_SIZE_Y_240FPS_SENSOR * 3 * 8,
        .pixelformat = V4L2_PIX_FMT_NV12,
        .crop = {
                .left = 0,
                .top = 0,
                .width = P1_WIN_SIZE_X_240FPS_SENSOR,
                .height = P1_WIN_SIZE_Y_240FPS_SENSOR,
            },
    },
};

static struct p1VideoNodeInfo gP1MainNodewith3ExpSensorInfos[] = {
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
        .width = P1_WIN_SIZE_X_3EXP_SENSOR,
        .height = P1_WIN_SIZE_Y_3EXP_SENSOR,
        .stride = 0,
        .sizeimage = P1_WIN_SIZE_X_3EXP_SENSOR *
                     P1_WIN_SIZE_Y_3EXP_SENSOR * 3 * 3,
        .pixelformat = V4L2_PIX_FMT_MTISP_SBGGR10,
    },
    {
        .memory_type = V4L2_MEMORY_DMABUF,
        .nodeId = NODE_ID_YUVO_1,
        .width = P1_WIN_SIZE_X_3EXP_SENSOR,
        .height = P1_WIN_SIZE_Y_3EXP_SENSOR,
        .stride = 800,
        .sizeimage = P1_WIN_SIZE_X_3EXP_SENSOR *
                     P1_WIN_SIZE_Y_3EXP_SENSOR * 3,
        .pixelformat = V4L2_PIX_FMT_NV12,
        .crop = {
                .left = 0,
                .top = 0,
                .width = P1_WIN_SIZE_X_3EXP_SENSOR,
                .height = P1_WIN_SIZE_Y_3EXP_SENSOR,
            },
    },
};

// videoNodes config
static struct p1VideoNodeInfo gP1SubNodeInfos[] = {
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
        .width = P1_WIN_SIZE_X,
        .height = P1_WIN_SIZE_Y,
        .stride = 0,
        .sizeimage = P1_WIN_SIZE_X * P1_WIN_SIZE_Y * 3,
        .pixelformat = V4L2_PIX_FMT_MTISP_SGRBG10,
    },
    {
        .memory_type = V4L2_MEMORY_DMABUF,
        .nodeId = NODE_ID_YUVO_1,
        .width = (P1_WIN_SIZE_X - 2 * RRZO_CROP_OFFSET) / 4,
        .height = (P1_WIN_SIZE_Y - 2 * RRZO_CROP_OFFSET) / 4,
        .stride = 800,
        .sizeimage = P1_WIN_SIZE_X * P1_WIN_SIZE_Y * 3,
        .pixelformat = V4L2_PIX_FMT_YUV420,
        .crop = {
                .left = RRZO_CROP_OFFSET,
                .top = RRZO_CROP_OFFSET,
                .width = P1_WIN_SIZE_X - 2 * RRZO_CROP_OFFSET,
                .height = P1_WIN_SIZE_Y - 2 * RRZO_CROP_OFFSET,
            },
    },
};

#endif  // HW_SENSOR_SAL_MGR_MC_V4L2_TEST_P1_NODECONFIG_H_
