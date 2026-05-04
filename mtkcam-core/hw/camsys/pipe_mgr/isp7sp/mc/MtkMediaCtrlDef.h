/*
 * Copyright (C) 2022 MediaTek Inc.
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

#ifndef HW_CAMSYS_PIPE_MGR_ISP7SP_MC_MTKMEDIACTRLDEF_H_
#define HW_CAMSYS_PIPE_MGR_ISP7SP_MC_MTKMEDIACTRLDEF_H_

#include <string>

/* enum for pads of raw pipeline */
enum Pad {
  MTK_RAW_SINK_BEGIN = 0,
  MTK_RAW_SINK = MTK_RAW_SINK_BEGIN,
  MTK_RAW_SINK_NUM,
  MTK_RAW_META_IN = MTK_RAW_SINK_NUM,
  MTK_RAW_RAWI_2_IN,
  MTK_RAW_SOURCE_BEGIN,
  MTK_RAW_MAIN_STREAM_OUT = MTK_RAW_SOURCE_BEGIN,
  MTK_RAW_PURE_RAW_OUT,
  MTK_RAW_YUVO_1_OUT,
  MTK_RAW_YUVO_2_OUT,
  MTK_RAW_YUVO_3_OUT,
  MTK_RAW_YUVO_4_OUT,
  MTK_RAW_YUVO_5_OUT,
  MTK_RAW_DRZS4NO_1_OUT,
  MTK_RAW_DRZS4NO_3_OUT,
  MTK_RAW_RZH1N2TO_1_OUT,
  MTK_RAW_RZH1N2TO_2_OUT,
  MTK_RAW_RZH1N2TO_3_OUT,
  // FIXME(MTK): add node flow
  MTK_RAW_DRZB2NO_1_OUT,
  // FIXME(MTK): add node flow
  MTK_RAW_IPU_OUT,
  MTK_RAW_MAIN_STREAM_SV_1_OUT,
  MTK_RAW_MAIN_STREAM_SV_2_OUT,
  MTK_RAW_META_OUT_BEGIN,
  MTK_RAW_META_OUT_0 = MTK_RAW_META_OUT_BEGIN,
  MTK_RAW_META_OUT_1,
  MTK_RAW_META_SV_OUT_0,
  MTK_RAW_META_SV_OUT_1,
  MTK_RAW_META_SV_OUT_2,
  MTK_RAW_PIPELINE_PADS_NUM,
};

/* enum for pads of camsv pipeline */
enum {
  MTK_CAMSV_SINK_BEGIN = 0,
  MTK_CAMSV_SINK = MTK_CAMSV_SINK_BEGIN,
  MTK_CAMSV_SINK_NUM,

  MTK_CAMSV_SOURCE_BEGIN = MTK_CAMSV_SINK_NUM,
  MTK_CAMSV_MAIN_STREAM_OUT = MTK_CAMSV_SOURCE_BEGIN,
  MTK_CAMSV_EXT_STREAM_OUT,
  MTK_CAMSV_PIPELINE_PADS_NUM,
};

#define META_IN_EN (1 << 0)
#define META_OUT_0_EN (1 << 1)
#define META_OUT_1_EN (1 << 2)
#define YUVO1_EN (1 << 4)
#define YUVO2_EN (1 << 5)
#define YUVO3_EN (1 << 6)
#define YUVO4_EN (1 << 7)
#define YUVO5_EN (1 << 8)
#define DRZS4NO1_EN (1 << 9)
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

typedef struct {
  std::string mdev_name = "mtk-cam";
  std::string sensor = "sensor";
  std::string seninf = "seninf";
  std::string raw_prefix = "raw";
  std::string camsv_prefix = "camsv";
  std::string mraw_prefix = "mraw";
  std::string rawi_suffix = "rawi";
  std::string tuning_source = "meta-input";
  std::string tuning_sink = "partial-meta";
  std::string ext_sink = "ext-meta";
  std::string raw_sink = "main-stream";
  std::string pure_raw_sink = "pure-raw";
  std::string camsv_sink = "main-stream";
  std::string ext_camsv_sink = "ext-stream";
  std::string yuvo_sink = "yuvo";
  std::string drzs4no_sink = "drzs4no";
  std::string drzb2no_sink = "drzb2no";
  std::string rzh1n2to_sink = "rzh1n2to";
  std::string ipuo_sink = "ipuo";
  std::string sv_imgo_sink = "sv-imgo";
  std::string mraw_tuning_source = "meta-input";
  std::string mraw_tuning_sink = "partial-meta";
} BasicName;

static constexpr bool enablePDE = ENABLE_PDE;

#endif  // HW_CAMSYS_PIPE_MGR_ISP7SP_MC_MTKMEDIACTRLDEF_H_
