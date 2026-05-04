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

#ifndef HW_SENSOR_SAL_MGR_V2_0_SAL_MTKMEDIACTRLDEF_H_
#define HW_SENSOR_SAL_MGR_V2_0_SAL_MTKMEDIACTRLDEF_H_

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
#define DRZB2NO1_EN (1 << 21)
#define IPUO_EN (1 << 22)
#define SVEXT_EN (1 << 23)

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
  NODE_ID_SV_MAIN_STREAM,
  NODE_ID_MAX,
};
#endif  // HW_SENSOR_SAL_MGR_V2_0_SAL_MTKMEDIACTRLDEF_H_
