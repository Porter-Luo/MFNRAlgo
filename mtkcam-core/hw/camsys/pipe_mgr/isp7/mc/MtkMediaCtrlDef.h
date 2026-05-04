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

#ifndef HW_CAMSYS_PIPE_MGR_ISP7_MC_MTKMEDIACTRLDEF_H_
#define HW_CAMSYS_PIPE_MGR_ISP7_MC_MTKMEDIACTRLDEF_H_

#include <string>

#define MEDIA_DEVICE_P1_MODEL_NAME "mtk-cam"
#define VIDEO_DEVICE_HUB_NAME "mtk-cam raw-0"
#define VIDEO_DEVICE_SENSOR_NAME "sensor0"
#define VIDEO_DEVICE_SENIF_NAME "seninf-0"
#define VIDEO_DEVICE_METAIN_NAME "mtk-cam raw-0 meta-input"
#define VIDEO_DEVICE_METAOUT0_NAME "mtk-cam raw-0 partial-meta-0"
#define VIDEO_DEVICE_METAOUT1_NAME "mtk-cam raw-0 partial-meta-1"
#define VIDEO_DEVICE_METAOUT2_NAME "mtk-cam raw-0 partial-meta-2"
#define VIDEO_DEVICE_IMGO_NAME "mtk-cam raw-0 main-stream"
#define VIDEO_DEVICE_YUVO1_NAME "mtk-cam raw-0 yuvo-1"
#define VIDEO_DEVICE_YUVO2_NAME "mtk-cam raw-0 yuvo-2"
#define VIDEO_DEVICE_YUVO3_NAME "mtk-cam raw-0 yuvo-3"
#define VIDEO_DEVICE_YUVO4_NAME "mtk-cam raw-0 yuvo-4"
#define VIDEO_DEVICE_YUVO5_NAME "mtk-cam raw-0 yuvo-5"
#define VIDEO_DEVICE_DRZS4NO1_NAME "mtk-cam raw-0 drzs4no-1"
#define VIDEO_DEVICE_DRZS4NO2_NAME "mtk-cam raw-0 drzs4no-2"
#define VIDEO_DEVICE_DRZS4NO3_NAME "mtk-cam raw-0 drzs4no-3"
#define VIDEO_DEVICE_RZH1N2TO1_NAME "mtk-cam raw-0 rzh1n2to-1"
#define VIDEO_DEVICE_RZH1N2TO2_NAME "mtk-cam raw-0 rzh1n2to-2"
#define VIDEO_DEVICE_RZH1N2TO3_NAME "mtk-cam raw-0 rzh1n2to-3"

#define VIDEO_DEVICE_HUB_NAME2 "mtk-cam raw-1"
#define VIDEO_DEVICE_SENSOR_NAME2 "sensor1"
#define VIDEO_DEVICE_SENIF_NAME2 "seninf-1"
#define VIDEO_DEVICE_METAIN_NAME2 "mtk-cam raw-1 meta-input"
#define VIDEO_DEVICE_METAOUT0_NAME2 "mtk-cam raw-1 partial-meta-0"
#define VIDEO_DEVICE_METAOUT1_NAME2 "mtk-cam raw-1 partial-meta-1"
#define VIDEO_DEVICE_METAOUT2_NAME2 "mtk-cam raw-1 partial-meta-2"
#define VIDEO_DEVICE_IMGO_NAME2 "mtk-cam raw-1 main-stream"
#define VIDEO_DEVICE_YUVO1_NAME2 "mtk-cam raw-1 yuvo-1"
#define VIDEO_DEVICE_YUVO2_NAME2 "mtk-cam raw-1 yuvo-2"
#define VIDEO_DEVICE_YUVO3_NAME2 "mtk-cam raw-1 yuvo-3"
#define VIDEO_DEVICE_YUVO4_NAME2 "mtk-cam raw-1 yuvo-4"
#define VIDEO_DEVICE_YUVO5_NAME2 "mtk-cam raw-1 yuvo-5"
#define VIDEO_DEVICE_DRZS4NO1_NAME2 "mtk-cam raw-1 drzs4no-1"
#define VIDEO_DEVICE_DRZS4NO2_NAME2 "mtk-cam raw-1 drzs4no-2"
#define VIDEO_DEVICE_DRZS4NO3_NAME2 "mtk-cam raw-1 drzs4no-3"
#define VIDEO_DEVICE_RZH1N2TO1_NAME2 "mtk-cam raw-1 rzh1n2to-1"
#define VIDEO_DEVICE_RZH1N2TO2_NAME2 "mtk-cam raw-1 rzh1n2to-2"
#define VIDEO_DEVICE_RZH1N2TO3_NAME2 "mtk-cam raw-1 rzh1n2to-3"

/* enum for pads of raw pipeline */
enum {
  MTK_RAW_SINK_BEGIN = 0,
  MTK_RAW_SINK = MTK_RAW_SINK_BEGIN,
  MTK_RAW_SINK_NUM,
  MTK_RAW_META_IN = MTK_RAW_SINK_NUM,
  MTK_RAW_RAWI_2_IN,
  MTK_RAW_RAWI_3_IN,
  MTK_RAW_RAWI_4_IN,
  MTK_RAW_SOURCE_BEGIN,
  MTK_RAW_MAIN_STREAM_OUT = MTK_RAW_SOURCE_BEGIN,
  MTK_RAW_YUVO_1_OUT,
  MTK_RAW_YUVO_2_OUT,
  MTK_RAW_YUVO_3_OUT,
  MTK_RAW_YUVO_4_OUT,
  MTK_RAW_YUVO_5_OUT,
  MTK_RAW_DRZS4NO_1_OUT,
  MTK_RAW_DRZS4NO_2_OUT,
  MTK_RAW_DRZS4NO_3_OUT,
  MTK_RAW_RZH1N2TO_1_OUT,
  MTK_RAW_RZH1N2TO_2_OUT,
  MTK_RAW_RZH1N2TO_3_OUT,
  MTK_RAW_MAIN_STREAM_SV_1_OUT,
  MTK_RAW_MAIN_STREAM_SV_2_OUT,
  MTK_RAW_META_OUT_BEGIN,
  MTK_RAW_META_OUT_0 = MTK_RAW_META_OUT_BEGIN,
  MTK_RAW_META_OUT_1,
  MTK_RAW_META_OUT_2,
  MTK_RAW_META_SV_OUT_0,
  MTK_RAW_META_SV_OUT_1,
  MTK_RAW_META_SV_OUT_2,
  MTK_RAW_PIPELINE_PADS_NUM,
};

#define HUB_IMGO_PAD MTK_RAW_MAIN_STREAM_OUT
#define HUB_YUVO1_PAD MTK_RAW_YUVO_1_OUT
#define HUB_YUVO2_PAD MTK_RAW_YUVO_2_OUT
#define HUB_YUVO3_PAD MTK_RAW_YUVO_3_OUT
#define HUB_YUVO4_PAD MTK_RAW_YUVO_4_OUT
#define HUB_YUVO5_PAD MTK_RAW_YUVO_5_OUT
#define HUB_DRZS4NO1_PAD MTK_RAW_DRZS4NO_1_OUT
#define HUB_DRZS4NO2_PAD MTK_RAW_DRZS4NO_2_OUT
#define HUB_DRZS4NO3_PAD MTK_RAW_DRZS4NO_3_OUT
#define HUB_RZH1N2TO1_PAD MTK_RAW_RZH1N2TO_1_OUT
#define HUB_RZH1N2TO2_PAD MTK_RAW_RZH1N2TO_2_OUT
#define HUB_RZH1N2TO3_PAD MTK_RAW_RZH1N2TO_3_OUT
#define HUB_SVIMGO1_PAD MTK_RAW_MAIN_STREAM_SV_1_OUT
#define HUB_SVIMGO2_PAD MTK_RAW_MAIN_STREAM_SV_2_OUT
#define HUB_META_IN_PAD MTK_RAW_META_IN
#define HUB_META_OUT0_PAD MTK_RAW_META_OUT_0
#define HUB_META_OUT1_PAD MTK_RAW_META_OUT_1
#define HUB_META_OUT2_PAD MTK_RAW_META_OUT_2
#define HUB_EXTMETA_OUT0_PAD MTK_RAW_META_SV_OUT_0
#define HUB_EXTMETA_OUT1_PAD MTK_RAW_META_SV_OUT_1
#define HUB_EXTMETA_OUT2_PAD MTK_RAW_META_SV_OUT_2
#define HUB_RAWI2_IN_PAD MTK_RAW_RAWI_2_IN


#define META_IN_EN (1 << 0)
#define META_OUT_0_EN (1 << 1)
#define META_OUT_1_EN (1 << 2)
#define META_OUT_2_EN (1 << 3)
#define YUVO1_EN (1 << 4)
#define YUVO2_EN (1 << 5)
#define YUVO3_EN (1 << 6)
#define YUVO4_EN (1 << 7)
#define YUVO5_EN (1 << 8)
#define DRZS4NO1_EN (1 << 9)
#define DRZS4NO2_EN (1 << 10)
#define DRZS4NO3_EN (1 << 11)
#define RZH1N2TO1_EN (1 << 12)
#define RZH1N2TO2_EN (1 << 13)
#define RZH1N2TO3_EN (1 << 14)
#define RAWI2_EN (1 << 15)
#define SVIMGO1_EN (1 << 16)
#define SVIMGO2_EN (1 << 17)
#define EXTMETA_0_EN (1 << 18)
#define EXTMETA_1_EN (1 << 19)
#define EXTMETA_2_EN (1 << 20)


enum NodeId {
  NODE_ID_UNKNOWN = 0,
  NODE_ID_META_STATS_CFG,
  NODE_ID_RAWI_2,
  NODE_ID_RAWI_3,
  NODE_ID_MAIN_STREAM,
  NODE_ID_YUVO_1,
  NODE_ID_YUVO_2,
  NODE_ID_YUVO_3,
  NODE_ID_YUVO_4,
  NODE_ID_YUVO_5,
  NODE_ID_DRZS4NO_1,
  NODE_ID_DRZS4NO_2,
  NODE_ID_DRZS4NO_3,
  NODE_ID_RZH1N2TO_1,
  NODE_ID_RZH1N2TO_2,
  NODE_ID_RZH1N2TO_3,
  NODE_ID_META_STATS_0,
  NODE_ID_META_STATS_1,
  NODE_ID_META_STATS_2,
  NODE_ID_SVIMGO_1,
  NODE_ID_SVIMGO_2,
  NODE_ID_EXTMETA_STATS_0,
  NODE_ID_EXTMETA_STATS_1,
  NODE_ID_EXTMETA_STATS_2,
  NODE_ID_MAX,
};

typedef struct {
  std::string mdev_name = "mtk-cam";
  std::string sensor_prefix = "sensor";
  std::string seninf_prefix = "seninf";
  std::string raw_prefix = "raw";
  std::string camsv_prefix = "camsv";
  std::string mraw_prefix = "mraw";
  std::string rawi_suffix = "rawi";
  std::string tuning_source_suffix = "meta-input";
  std::string tuning_sink_infix = "partial-meta";
  std::string ext_sink_infix = "ext-meta";
  std::string raw_sink_suffix = "main-stream";
  std::string camsv_sink_suffix = "main-stream";
  std::string yuvo_sink_inffix = "yuvo";
  std::string drzs4no_sink_infix = "drzs4no";
  std::string rzh1n2to_sink_infix = "rzh1n2to";
  std::string sv_imgo_sink_infix = "sv-imgo";
  std::string mraw_tuning_source_suffix = "meta-input";
  std::string mraw_tuning_sink_infix = "partial-meta";
} BasicName;

#endif  // HW_CAMSYS_PIPE_MGR_ISP7_MC_MTKMEDIACTRLDEF_H_

