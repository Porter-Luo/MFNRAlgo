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

#ifndef HW_SENSOR_SAL_MGR_META_DEFAULT_H_
#define HW_SENSOR_SAL_MGR_META_DEFAULT_H_

#include <string.h>

#include "./mtk_cam-fw-stats.h"
#include "table/cac_table.h"
#include "table/ggm_table.h"
#include "table/lsci_table.h"

#if 0
static inline void set_default_bpc_rN(mtk_cam_uapi_meta_raw_stats_cfg* config,
                                      int N);
static inline void set_default_obc_rN(mtk_cam_uapi_meta_raw_stats_cfg* config,
                                      int N);
static inline void set_default_cac(mtk_cam_uapi_meta_raw_stats_cfg* config);
static inline void set_default_dgn(mtk_cam_uapi_meta_raw_stats_cfg* config);
static inline void set_default_lsc(mtk_cam_uapi_meta_raw_stats_cfg* config);
static inline void set_default_wb(mtk_cam_uapi_meta_raw_stats_cfg* config);
static inline void set_default_hlr(mtk_cam_uapi_meta_raw_stats_cfg* config);
static inline void set_default_ltm(mtk_cam_uapi_meta_raw_stats_cfg* config);
static inline void set_default_ltms(mtk_cam_uapi_meta_raw_stats_cfg* config);
static inline void set_default_dm(mtk_cam_uapi_meta_raw_stats_cfg* config);
static inline void set_default_ae_awb(mtk_cam_uapi_meta_raw_stats_cfg* config);
static inline void set_default_ccm_rN(mtk_cam_uapi_meta_raw_stats_cfg* config,
                                      int N);
static inline void set_default_ggm_rN(mtk_cam_uapi_meta_raw_stats_cfg* config,
                                      int N);
static inline void set_default_g2c_rN(mtk_cam_uapi_meta_raw_stats_cfg* config,
                                      int N);
static inline void set_default_af(mtk_cam_uapi_meta_raw_stats_cfg* config,
                                  int tg_w,
                                  int tg_h);
static inline void set_default_tsf(mtk_cam_uapi_meta_raw_stats_cfg* config);
static inline void set_default_flk(mtk_cam_uapi_meta_raw_stats_cfg* config,
                                   int tg_w,
                                   int tg_h);
static inline void set_default_tcy_rN(mtk_cam_uapi_meta_raw_stats_cfg* config,
                                      int N);
static inline void set_default_drzh2n_rN(
    mtk_cam_uapi_meta_raw_stats_cfg* config,
    int N);
static inline void set_default_drzs8t_rN(
    mtk_cam_uapi_meta_raw_stats_cfg* config,
    int N);
static inline void set_default_drzs4n_rN(
    mtk_cam_uapi_meta_raw_stats_cfg* config,
    int N);

static inline void set_default_bpc_rN(mtk_cam_uapi_meta_raw_stats_cfg* config,
                                      int N) {
  mtk_cam_uapi_regmap_raw_bpc* bpc = nullptr;

  switch (N) {
    case 1:
      config->prot.bpc_r1_enable = 1;
      bpc = &config->prot.bpc_r1;
      break;
    case 2:
      config->prot.bpc_r2_enable = 1;
      bpc = &config->prot.bpc_r2;
      break;
    case 3:
      config->prot.bpc_r3_enable = 1;
      bpc = &config->prot.bpc_r3;
      break;
  }
  assert(bpc);

  bpc->BPC_BPC_FUNC_CON.Raw = 0x80000000;
  bpc->BPC_BPC_IN_TH_1.Raw = 0x5c01f4;
  bpc->BPC_BPC_IN_TH_2.Raw = 0x3c60588;
  bpc->BPC_BPC_IN_TH_3.Raw = 0x53b0600;
  bpc->BPC_BPC_IN_TH_4.Raw = 0x51a0e94;
  bpc->BPC_BPC_IN_TH_5.Raw = 0x93000000;
  bpc->BPC_BPC_C_TH_1.Raw = 0xb40324;
  bpc->BPC_BPC_C_TH_2.Raw = 0x2f00658;
  bpc->BPC_BPC_C_TH_3.Raw = 0x720e600;
  bpc->BPC_BPC_DET.Raw = 0x530a2400;
  bpc->BPC_BPC_COR.Raw = 0x1414640;
  bpc->BPC_BPC_RANK.Raw = 0x24800000;
  bpc->BPC_BPC_BLD_1.Raw = 0x6402800;
  bpc->BPC_BPC_BLD_2.Raw = 0x80000000;
  bpc->BPC_BPC_LL.Raw = 0x0;
  bpc->BPC_CT_CON.Raw = 0x20040090;
  bpc->BPC_CT_BLD_1.Raw = 0x0;
  bpc->BPC_CT_BLD_2.Raw = 0x8400000;
  bpc->BPC_PDC_CON.Raw = 0x20000000;
  bpc->BPC_PDC_CUR_BI.Raw = 0x2860007;
  bpc->BPC_PDC_CUR_AG.Raw = 0x78000000;
  bpc->BPC_PDC_TH_N.Raw = 0x5000000;
  bpc->BPC_PDC_DIFF_TH_GR_1.Raw = 0x1ffe000;
  bpc->BPC_PDC_DIFF_TH_GR_2.Raw = 0x1fffffe;
  bpc->BPC_PDC_DIFF_TH_GR_3.Raw = 0x1fffffe;
  bpc->BPC_PDC_DIFF_TH_GB_1.Raw = 0x1ffe000;
  bpc->BPC_PDC_DIFF_TH_GB_2.Raw = 0x1fffffe;
  bpc->BPC_PDC_DIFF_TH_GB_3.Raw = 0x1fffffe;
  bpc->BPC_PDC_DIFF_TH_R_1.Raw = 0x1ffe000;
  bpc->BPC_PDC_DIFF_TH_R_2.Raw = 0x1fffffe;
  bpc->BPC_PDC_DIFF_TH_R_3.Raw = 0x1fffffe;
  bpc->BPC_PDC_DIFF_TH_B_1.Raw = 0x1ffe000;
  bpc->BPC_PDC_DIFF_TH_B_2.Raw = 0x1fffffe;
  bpc->BPC_PDC_DIFF_TH_B_3.Raw = 0x1fffffe;
  bpc->BPC_PDC_BLD_WT.Raw = 0x78;
  bpc->BPC_PDC_GAIN_G.Raw = 0x40040000;
  bpc->BPC_PDC_GAIN_RB.Raw = 0x40040000;
  bpc->BPC_PDC_OS_TH.Raw = 0xbb800000;
  bpc->BPC_BPC_ZHDR_TUN.Raw = 0x50000000;
  bpc->BPC_BPC_OBC_ZOFST.Raw = 0xf8000000;
  bpc->BPC_BPC_PD_EXC_CON.Raw = 0x5000000;
  bpc->BPC_BPC_AUX_MAP_FW.Raw = 0x0;
  bpc->BPC_CT_RCCC_CT_FW.Raw = 0x7000000;
  bpc->BPC_PDC_CUR_AG_FW.Raw = 0xffefff00;
  bpc->BPC_BPC_ZHDR_CON_FW.Raw = 0x0;
  bpc->BPC_BPC_ZHDR_RMG_FW.Raw = 0x40207f80;
  bpc->BPC_BPC_OBC_OFST_R_FW.Raw = 0xfffc0000;
  bpc->BPC_BPC_OBC_OFST_B_FW.Raw = 0xfffc0000;
  bpc->BPC_BPC_OBC_OFST_GR_FW.Raw = 0xfffc0000;
  bpc->BPC_BPC_OBC_OFST_GB_FW.Raw = 0xfffc0000;
}

static inline void set_default_obc_rN(mtk_cam_uapi_meta_raw_stats_cfg* config,
                                      int N) {
  mtk_cam_uapi_regmap_raw_obc* obc = nullptr;

  switch (N) {
    case 1:
      config->prot.obc_r1_enable = 1;
      obc = &config->prot.obc_r1;
      break;
    case 2:
      config->prot.obc_r2_enable = 1;
      obc = &config->prot.obc_r2;
      break;
    case 3:
      config->prot.obc_r3_enable = 1;
      obc = &config->prot.obc_r3;
      break;
  }
  assert(obc);

  obc->OBC_DBS.Raw = 0x00000110;
  obc->OBC_GRAY_BLD_0.Raw = 0x00000064;
  obc->OBC_GRAY_BLD_1.Raw = 0x2ab10d00;
  obc->OBC_WBG_RB.Raw = 0x02000200;
  obc->OBC_WBG_G.Raw = 0x00000200;
  obc->OBC_WBIG_RB.Raw = 0x02000200;
  obc->OBC_WBIG_G.Raw = 0x00000200;
  obc->OBC_OBG_RB.Raw = 0x02220222;
  obc->OBC_OBG_G.Raw = 0x02220222;
  obc->OBC_OFFSET_R.Raw = 0x003fff00;
  obc->OBC_OFFSET_GR.Raw = 0x003fff00;
  obc->OBC_OFFSET_GB.Raw = 0x003fff00;
  obc->OBC_OFFSET_B.Raw = 0x003fff00;
}
void set_default_fus(mtk_cam_uapi_meta_raw_stats_cfg* config) {
  config->prot.fus_enable = 1;
  auto fus_r1 = &config->prot.fus_r1;
  fus_r1->FUS_RATIO_AE.Raw = 0x100010;
  fus_r1->FUS_RATIO_AE2.Raw = 0x10;
  fus_r1->FUS_ALIGN.Raw = 0x100010;
  fus_r1->FUS_TUNE_1.Raw = 0x777;
  fus_r1->FUS_TUNE_2.Raw = 0x98250ff0;
  fus_r1->FUS_PFUS0.Raw = 0x200;
  fus_r1->FUS_PFUS2.Raw = 0x200;
  fus_r1->FUS_PFUS3.Raw = 0x2000000;
  fus_r1->FUS_PFUS4.Raw = 0x90000;
  fus_r1->FUS_PFUS5.Raw = 0x9900000;
  fus_r1->FUS_NR_TUNE_0.Raw = 0x3100000;
  fus_r1->FUS_NR_TUNE_1.Raw = 0x3100000;
  fus_r1->FUS_NR_TUNE_2.Raw = 0x3100000;
  fus_r1->FUS_NR_TUNE_3.Raw = 0x3100000;
  fus_r1->FUS_MO_TH_0.Raw = 0x200802;
  fus_r1->FUS_MO_TH_1.Raw = 0x300c03;
  fus_r1->FUS_MO_TH_2.Raw = 0x501405;
  fus_r1->FUS_MO_TH_3.Raw = 0x802008;
  fus_r1->FUS_MO_TH_4.Raw = 0xb02c0b;
  fus_r1->FUS_MO_TH_5.Raw = 0x1004010;
  fus_r1->FUS_MO_TH_6.Raw = 0x1705c17;
  fus_r1->FUS_MO_TH_7.Raw = 0x2008020;
  fus_r1->FUS_MO_TH_8.Raw = 0x2d0b42d;
  fus_r1->FUS_MO_TH_9.Raw = 0x4010040;
  fus_r1->FUS_CONFIG.Raw = 0x227;
}

static inline void set_default_cac(mtk_cam_uapi_meta_raw_stats_cfg* config) {
  config->prot.cac_enable = 0;
  auto cac_param = &config->prot.cac_param;
  auto cac_r1 = &config->prot.cac_r1;

  cac_param->x_size = 84; /* CAC_TBL_HSIZE * 4 */
  cac_param->y_size = 16; /* CAC_TBL_VSIZE */
  cac_param->stride = 84; /* CAC_FULL_TBL_HSIZE * 4 */
  memcpy(cac_param->table, cac_table, sizeof(cac_table));

  /* CAC use default */
  cac_r1->CAC_ATPG.Raw = 0x0;
  cac_r1->CAC_TILE.Raw = 0x44f;
  cac_r1->CAC_HW_CONFIG.Raw = 0x1;
}

static inline void set_default_dgn(mtk_cam_uapi_meta_raw_stats_cfg* config) {
  config->dgn_enable = 1;
  auto dgn_param = &config->dgn_param;

  /* DGN use default */
  dgn_param->gain = 0x1000;
}

static inline void set_default_lsc(mtk_cam_uapi_meta_raw_stats_cfg* config) {
  config->prot.lsc_enable = 1;

  auto lsc_param = &config->prot.lsc_param;
  auto lsc_r1 = &config->prot.lsc_r1;

  lsc_param->x_blk_num = 16; /* fixed value in ISP7 */
  lsc_param->y_blk_num = 16; /* fixed value in ISP7 */

  lsc_param->x_size = 2048; /* fix valued in ISP7 from Kaiyu */
  lsc_param->y_size = 16;   /* fix valued in ISP7 from Kaiyu */
  lsc_param->stride = 2048; /* fix valued in ISP7 from Kaiyu */
  memcpy(lsc_param->table, lsc_table, sizeof(lsc_table));

  lsc_r1->LSC_RATIO.Raw = 0x20;
}

static inline void set_default_wb(mtk_cam_uapi_meta_raw_stats_cfg* config) {
  config->wb_enable = 1;
  auto wb_param = &config->wb_param;
  auto wb_param_prot = &config->prot.wb_param;

  /* WB use default */
  wb_param->gain_b = 0x200;
  wb_param->gain_g = 0x200;
  wb_param->gain_r = 0x200;
  wb_param->clip = 0xffffff;

  wb_param_prot->debug_info[0] = 0x0;
  wb_param_prot->debug_info[1] = 0x1;
  wb_param_prot->debug_info[2] = 0x2000200;
  wb_param_prot->debug_info[3] = 0x2000200;
  wb_param_prot->debug_info[4] = 0x2000200;
  wb_param_prot->debug_info[5] = 0x2000200;
  wb_param_prot->debug_info[6] = 0x2000200;
  wb_param_prot->debug_info[7] = 0x2000200;
  wb_param_prot->debug_info[8] = 0x2000200;
  wb_param_prot->debug_info[9] = 0x2000200;
  wb_param_prot->debug_info[10] = 0x2000200;
  wb_param_prot->debug_info[11] = 0x2000200;
  wb_param_prot->debug_info[12] = 0x2000200;
  wb_param_prot->debug_info[13] = 0x2000200;
  wb_param_prot->debug_info[14] = 0xdac;
  wb_param_prot->debug_info[15] = 0x1194;
  wb_param_prot->debug_info[16] = 0x7b0c;
  wb_param_prot->debug_info[17] = 0x82dc;
  wb_param_prot->debug_info[18] = 0x0;
  wb_param_prot->debug_info[19] = 0x0;
  wb_param_prot->debug_info[20] = 0x0;
  wb_param_prot->debug_info[21] = 0x0;
  wb_param_prot->debug_info[22] = 0x0;
  wb_param_prot->debug_info[23] = 0x0;
  wb_param_prot->debug_info[24] = 0x0;
  wb_param_prot->debug_info[25] = 0x0;
  wb_param_prot->debug_info[26] = 0x0;
  wb_param_prot->debug_info[27] = 0x0;
  wb_param_prot->debug_info[28] = 0x0;
  wb_param_prot->debug_info[29] = 0x0;
  wb_param_prot->debug_info[30] = 0x0;
  wb_param_prot->debug_info[31] = 0x0;
  wb_param_prot->debug_info[32] = 0x0;
  wb_param_prot->debug_info[33] = 0x0;
  wb_param_prot->debug_info[34] = 0x0;
  wb_param_prot->debug_info[35] = 0x0;
  wb_param_prot->debug_info[36] = 0x0;
  wb_param_prot->debug_info[37] = 0x0;
}

static inline void set_default_hlr(mtk_cam_uapi_meta_raw_stats_cfg* config) {
  config->prot.hlr_enable = 1;
  auto hlr_r1 = &config->prot.hlr_r1;

  /* HLR use default */
  hlr_r1->HLR_EST_Y0.Raw = 0x40000000;
  hlr_r1->HLR_EST_Y1.Raw = 0xc400900;
  hlr_r1->HLR_EST_Y2.Raw = 0xf040e10;
  hlr_r1->HLR_EST_Y3.Raw = 0x10000f81;
  hlr_r1->HLR_EST_X0.Raw = 0x8000000;
  hlr_r1->HLR_EST_X1.Raw = 0xe000c00;
  hlr_r1->HLR_EST_X2.Raw = 0xf800f00;
  hlr_r1->HLR_EST_X3.Raw = 0x10000fc0;
  hlr_r1->HLR_EST_S0.Raw = 0x6814020;
  hlr_r1->HLR_EST_S1.Raw = 0x7d1e874;
  hlr_r1->HLR_EST_S2.Raw = 0x7f;
  hlr_r1->HLR_LMG.Raw = 0x4034012;
  hlr_r1->HLR_PRT.Raw = 0x1100400;
  hlr_r1->HLR_CLP.Raw = 0x3fffff;
  hlr_r1->HLR_EFCT.Raw = 0x7fffff;
  hlr_r1->HLR_EST_DYN.Raw = 0x41010;
  hlr_r1->HLR_LINK.Raw = 0xb;
}

static inline void set_default_ltm(mtk_cam_uapi_meta_raw_stats_cfg* config) {
  config->prot.ltm_enable = 1;
  auto ltm_r1 = &config->prot.ltm_r1;

  /* use default from coda */
  ltm_r1->LTM_CTRL.Raw = 0x1;
  ltm_r1->LTM_BLK_NUM.Raw = 0x90c;
  ltm_r1->LTM_MAX_DIV.Raw = 0x10080;
  ltm_r1->LTM_CLIP.Raw = 0x20;
  ltm_r1->LTM_CFG.Raw = 0x1;
  ltm_r1->LTM_CLIP_TH.Raw = 0x1000;
  ltm_r1->LTM_GAIN_MAP.Raw = 0x4100510;
  ltm_r1->LTM_CVNODE_GRP0.Raw = 0x10000;
  ltm_r1->LTM_CVNODE_GRP1.Raw = 0x160009;
  ltm_r1->LTM_CVNODE_GRP2.Raw = 0x44002a;
  ltm_r1->LTM_CVNODE_GRP3.Raw = 0x900067;
  ltm_r1->LTM_CVNODE_GRP4.Raw = 0xfb00c1;
  ltm_r1->LTM_CVNODE_GRP5.Raw = 0x186013c;
  ltm_r1->LTM_CVNODE_GRP6.Raw = 0x23401d9;
  ltm_r1->LTM_CVNODE_GRP7.Raw = 0x3050298;
  ltm_r1->LTM_CVNODE_GRP8.Raw = 0x3fa037b;
  ltm_r1->LTM_CVNODE_GRP9.Raw = 0x5140482;
  ltm_r1->LTM_CVNODE_GRP10.Raw = 0x65505b0;
  ltm_r1->LTM_CVNODE_GRP11.Raw = 0x7bc0703;
  ltm_r1->LTM_CVNODE_GRP12.Raw = 0x94a087e;
  ltm_r1->LTM_CVNODE_GRP13.Raw = 0xb010a21;
  ltm_r1->LTM_CVNODE_GRP14.Raw = 0xce10bec;
  ltm_r1->LTM_CVNODE_GRP15.Raw = 0xeea0de0;
  ltm_r1->LTM_CVNODE_GRP16.Raw = 0xfff;
  ltm_r1->LTM_ACT_WIN_X.Raw = 0x1fff0000;
  ltm_r1->LTM_ACT_WIN_Y.Raw = 0x1fff0000;

  const int step = (1U << 14) / MTK_CAM_UAPI_LTM_CURVE_SIZE_2;
  for (int i = 0; i < MTK_CAM_UAPI_LTM_CURVE_SIZE_2; i++)
    ltm_r1->LTMTC_CURVE[i].Raw = step * (i + 1) << 16 | step * i;

  const int clp_step = (1U << 14) / MTK_CAM_UAPI_LTM_CLP_SIZE_2;
  for (int i = 0; i < MTK_CAM_UAPI_LTM_CLP_SIZE_2; i++)
    ltm_r1->LTMTC_CLP[i].Raw = clp_step * (i + 1) << 16 | clp_step * i;
}

static inline void set_default_ltms(mtk_cam_uapi_meta_raw_stats_cfg* config) {
  config->prot.ltms_enable = 1;
  auto ltms_r1 = &config->prot.ltms_r1;
  auto ltms_prot = &config->prot.ltms_param;

  ltms_r1->LTMS_MAX_DIV.Raw = 0x10080;
  ltms_r1->LTMS_BLKHIST_LB.Raw = 0x0;
  ltms_r1->LTMS_BLKHIST_MB.Raw = 0x3fff;
  ltms_r1->LTMS_BLKHIST_UB.Raw = 0x3ffff;
  ltms_r1->LTMS_BLKHIST_INT.Raw = 0x1e000200;
  ltms_r1->LTMS_CLIP_TH_CAL.Raw = 0xff000a;
  ltms_r1->LTMS_CLIP_TH_LB.Raw = 0xfff;
  ltms_r1->LTMS_CLIP_TH_HB.Raw = 0x3fffff;
  ltms_r1->LTMS_GLBHIST_INT.Raw = 0x101;

  ltms_prot->ratio_x_start = 0;
  ltms_prot->ratio_y_start = 200;
  ltms_prot->ratio_x_end = 1000;
  ltms_prot->ratio_y_end = 800;
}

static inline void set_default_dm(mtk_cam_uapi_meta_raw_stats_cfg* config,
                                  int tg_w,
                                  int tg_h) {
  config->prot.dm_tuning_enable = 1;

  auto DM = &config->prot.dm_r1;
  auto SLK = &config->prot.slk_param;

  SLK->center_x = tg_w;
  SLK->center_y = tg_h;
  SLK->gain0 = 0;
  SLK->gain1 = 32;
  SLK->gain2 = 64;
  SLK->gain3 = 128;
  SLK->gain4 = 256;

  unsigned int r = ((SLK->center_x + SLK->center_y) * 1488) >> 11;
  SLK->radius_0 = r * 3 / 10;
  SLK->radius_1 = r * 6 / 10;
  SLK->radius_2 = r * 8 / 10;

  /* default from coda */
  DM->DM_INTP_CRS.Raw = 0x10144;
  DM->DM_INTP_NAT.Raw = 0x300600;
  DM->DM_INTP_AUG.Raw = 0x600600;
  DM->DM_LUMA_LUT1.Raw = 0x7ff0100;
  DM->DM_LUMA_LUT2.Raw = 0x2008020;
  DM->DM_SL_CTL.Raw = 0x3fffe0;
  DM->DM_HFTD_CTL.Raw = 0x8420000;
  DM->DM_NR_STR.Raw = 0x81028000;
  DM->DM_NR_ACT.Raw = 0x50;
  DM->DM_HF_STR.Raw = 0x0;
  DM->DM_HF_ACT1.Raw = 0x145034dc;
  DM->DM_HF_ACT2.Raw = 0x34ff55;
  DM->DM_CLIP.Raw = 0xdf2064;
  DM->DM_DSB.Raw = 0x6d6;
  DM->DM_P1_ACT.Raw = 0x5555;
  DM->DM_LR_RAT.Raw = 0xf;
  DM->DM_HFTD_CTL2.Raw = 0x410;
  DM->DM_EST_CTL.Raw = 0x0;
  DM->DM_SPARE_2.Raw = 0x0;
  DM->DM_SPARE_3.Raw = 0x0;
  DM->DM_INT_CTL.Raw = 0x14f53;
  DM->DM_EE.Raw = 0x210;
  DM->DM_LMT.Raw = 0x17894;
  DM->DM_RCCC.Raw = 0xc0;
  DM->DM_HFD_1.Raw = 0xff7286;
  DM->DM_HFD_2.Raw = 0x1100;
}

static inline void set_default_ggm_rN(mtk_cam_uapi_meta_raw_stats_cfg* config,
                                      int N) {
  mtk_cam_uapi_regmap_raw_ggm* ggm = nullptr;
  switch (N) {
    case 1:
      config->prot.ggm_r1_tuning_enable = 1;
      ggm = &config->prot.ggm_r1;
      break;
    case 2:
      config->prot.ggm_r2_tuning_enable = 1;
      ggm = &config->prot.ggm_r2;
      break;
    case 3:
      config->prot.ggm_r3_tuning_enable = 1;
      ggm = &config->prot.ggm_r3;
      break;
    default:
      LOGD("wrong N");
      return;
  }
  assert(ggm);

  static_assert(sizeof(default_ggm) == 256 * 4, "wrong ggm table size");
  static_assert(sizeof(ggm->GGM_LUT) == 256 * 4, "wrong ggm table size");

  memcpy(ggm->GGM_LUT, default_ggm, sizeof(default_ggm));
  ggm->GGM_CTRL.Raw = 0xf07fe;
}

static inline void set_default_ae_awb(mtk_cam_uapi_meta_raw_stats_cfg* config,
                                      int tg_w,
                                      int tg_h) {
  config->ae_awb_enable = 1;
  auto awb_param = &config->awb_param;
  auto awb_prot_param = &config->prot.awb_param;

  awb_param->stat_en = 1;
  awb_param->windownum_x = 120;
  awb_param->windownum_y = 90;
  awb_param->lowthreshold_r = 0x1;
  awb_param->lowthreshold_g = 0x1;
  awb_param->lowthreshold_b = 0x1;
  awb_param->highthreshold_r = 0xffe;
  awb_param->highthreshold_g = 0xffe;
  awb_param->highthreshold_b = 0xffe;
  awb_param->lightsrc_lowthreshold_r = 0x10;
  awb_param->lightsrc_lowthreshold_g = 0x10;
  awb_param->lightsrc_lowthreshold_b = 0x10;
  awb_param->lightsrc_highthreshold_r = 0xfe0;
  awb_param->lightsrc_highthreshold_g = 0xfe0;
  awb_param->lightsrc_highthreshold_b = 0xfe0;
  awb_param->pregainlimit_r = 0xffff;
  awb_param->pregainlimit_g = 0xffff;
  awb_param->pregainlimit_b = 0xffff;
  awb_param->pregain_r = 0x200;
  awb_param->pregain_g = 0x200;
  awb_param->pregain_b = 0x200;
  awb_param->valid_datawidth = 0xfff;
  awb_param->hdr_support_en = 1;
  awb_param->stat_mode = 1;
  awb_param->error_ratio = 40;
  awb_param->format_shift = 0x0;

  awb_param->csc_ccm[0] = 0x200;
  awb_param->csc_ccm[1] = 0x0;
  awb_param->csc_ccm[2] = 0x200;
  awb_param->csc_ccm[3] = 0x0;
  awb_param->csc_ccm[4] = 0x200;
  awb_param->csc_ccm[5] = 0x0;
  awb_param->csc_ccm[6] = 0x200;
  awb_param->csc_ccm[7] = 0x0;
  awb_param->csc_ccm[8] = 0x200;
  awb_param->acc = 0x9;

  auto set_awbxv_win = [awb_param](int idx, int r, int l, int d, int u) {
    awb_param->awbxv_win_r[idx] = r;
    awb_param->awbxv_win_l[idx] = l;
    awb_param->awbxv_win_d[idx] = d;
    awb_param->awbxv_win_u[idx] = u;
  };
  set_awbxv_win(0, 0, 0, 0, 0);
  set_awbxv_win(1, -179, -703, -330, -443);
  set_awbxv_win(2, -179, -841, -443, -649);
  set_awbxv_win(3, -14, -179, -361, -511);
  set_awbxv_win(4, 12, -179, -511, -614);
  set_awbxv_win(5, 177, -14, -361, -511);
  set_awbxv_win(6, 391, 177, -361, -476);
  set_awbxv_win(7, 177, 12, -511, -614);
  set_awbxv_win(8, 0, 0, 0, 0);
  set_awbxv_win(9, 0, 0, 0, 0);

  awb_param->pregain2_r = 0x200;
  awb_param->pregain2_g = 0x200;
  awb_param->pregain2_b = 0x200;
  awb_param->postgain2_hi_g = 0x200;
  awb_param->postgain2_hi_r = 0x200;
  awb_param->postgain2_hi_b = 0x200;
  awb_param->postgain2_med_g = 0x200;
  awb_param->postgain2_med_r = 0x200;
  awb_param->postgain2_med_b = 0x200;
  awb_param->postgain2_low_g = 0x200;
  awb_param->postgain2_low_r = 0x200;
  awb_param->postgain2_low_b = 0x200;

  awb_param->med_region[0] = 0x0;
  awb_param->med_region[1] = 0x0;
  awb_param->med_region[2] = 0x0;
  awb_param->med_region[3] = 0x0;
  awb_param->low_region[0] = 0x0;
  awb_param->low_region[1] = 0x0;
  awb_param->low_region[2] = 0x0;
  awb_param->low_region[3] = 0x0;

  awb_prot_param->rot_cos = 256;
  awb_prot_param->rot_sin = 0;

  /* ---- AE ---- */
  auto ae_param = &config->ae_param;

  auto fn_set_hist_cfg = [tg_w, tg_h](mtk_cam_uapi_ae_hist_cfg* hist_cfg,
                                      bool en, int bin_mode) {
    return [hist_cfg, en, bin_mode, tg_w, tg_h](int idx, int opt, int x_lo,
                                                int x_hi, int y_lo, int y_hi) {
      hist_cfg[idx].hist_en = en;
      hist_cfg[idx].hist_bin = bin_mode;
      hist_cfg[idx].hist_opt = opt;
      hist_cfg[idx].hist_y_hi = y_hi * tg_h / 100;
      hist_cfg[idx].hist_y_low = y_lo * tg_h / 100;
      hist_cfg[idx].hist_x_hi = x_hi * tg_w / 100;
      hist_cfg[idx].hist_x_low = x_lo * tg_w / 100;
    };
  };

  auto set_le_hist =
      fn_set_hist_cfg(&ae_param->pixel_hist_win_cfg_le[0], true, 4);
  auto set_se_hist =
      fn_set_hist_cfg(&ae_param->pixel_hist_win_cfg_se[0], true, 1);

#if 0
    set_le_hist(0, 4, 10,  20,  0,  20);
    set_le_hist(1, 4, 20,  40, 20,  40);
    set_le_hist(2, 4, 40,  60, 40,  60);
    set_le_hist(3, 4, 60,  80, 60,  80);
    set_le_hist(4, 4, 80,  90, 80,  95);
    set_le_hist(5, 4, 80,  90,  0,  20);

    set_se_hist(0, 4,  0,  20, 10,  20);
    set_se_hist(1, 4, 20,  40, 20,  40);
    set_se_hist(2, 4, 40,  60, 40,  60);
    set_se_hist(3, 4, 60,  80, 60,  80);
    set_se_hist(4, 4, 80, 100, 80, 100);
    set_se_hist(5, 4, 80, 100,  0,  20);
#else
  set_le_hist(0, 3, 0, 100, 0, 100);
  set_le_hist(1, 0, 0, 100, 0, 100);
  set_le_hist(2, 1, 0, 100, 0, 100);
  set_le_hist(3, 2, 0, 100, 0, 100);
  set_le_hist(4, 4, 0, 100, 0, 100);
  set_le_hist(5, 4, 25, 75, 25, 75);

  set_se_hist(0, 3, 0, 100, 0, 100);
  set_se_hist(1, 0, 0, 100, 0, 100);
  set_se_hist(2, 1, 0, 100, 0, 100);
  set_se_hist(3, 2, 0, 100, 0, 100);
  set_se_hist(4, 4, 0, 100, 0, 100);
  set_se_hist(5, 4, 25, 75, 25, 75);
#endif
  ae_param->hdr_ratio = 100;
  ae_param->aai_r1_enable = 0;
  ae_param->roi_hist_cfg_le[0].hist_en = 0;
  ae_param->roi_hist_cfg_le[1].hist_en = 0;
  ae_param->roi_hist_cfg_le[2].hist_en = 0;
  ae_param->roi_hist_cfg_le[3].hist_en = 0;
  ae_param->roi_hist_cfg_se[0].hist_en = 0;
  ae_param->roi_hist_cfg_se[1].hist_en = 0;
  ae_param->roi_hist_cfg_se[2].hist_en = 0;
  ae_param->roi_hist_cfg_se[3].hist_en = 0;
  ae_param->roi_hist_cfg_le[0].hist_opt = 0;
  ae_param->roi_hist_cfg_le[1].hist_opt = 0;
  ae_param->roi_hist_cfg_le[2].hist_opt = 0;
  ae_param->roi_hist_cfg_le[3].hist_opt = 0;
  ae_param->roi_hist_cfg_se[0].hist_opt = 0;
  ae_param->roi_hist_cfg_se[1].hist_opt = 0;
  ae_param->roi_hist_cfg_se[2].hist_opt = 0;
  ae_param->roi_hist_cfg_se[3].hist_opt = 0;
}

static inline void set_default_af(mtk_cam_uapi_meta_raw_stats_cfg* config,
                                  int tg_w,
                                  int tg_h) {
  config->af_enable = 1;
  auto af_param = &config->af_param;

  af_param->roi.left = 0;
  af_param->roi.top = 0;
  af_param->roi.width = tg_w;
  af_param->roi.height = tg_h;
  af_param->th_sat_g = 0xFA;
  af_param->th_v = 2;
  af_param->th_h[0] = af_param->th_h[1] = af_param->th_h[2] = 2;
  af_param->blk_pixel_xnum = 0x10;
  af_param->blk_pixel_ynum = 0x10;
  af_param->fir_type = 0;
  af_param->iir_type = 0;
  af_param->data_gain[0] = 0x2;
  af_param->data_gain[1] = 0x4;
  af_param->data_gain[2] = 0x8;
  af_param->data_gain[3] = 0x10;
  af_param->data_gain[4] = 0x20;
  af_param->data_gain[5] = 0x40;
  af_param->data_gain[6] = 0x80;
}

static inline void set_default_tsf(mtk_cam_uapi_meta_raw_stats_cfg* config) {
  config->tsf_enable = 1;
  auto tsf_param = &config->tsf_param;
  auto tsf = &config->prot.tsfs_r1;

  tsf_param->horizontal_num = 40;
  tsf_param->vertical_num = 30;

  tsf->TSFS_DGAIN.Raw = 0x800;
}

static inline void set_default_flk(mtk_cam_uapi_meta_raw_stats_cfg* config,
                                   int tg_w,
                                   int tg_h) {
  config->flk_enable = 0;
  auto flk_param = &config->flk_param;
  (void)tg_w, (void)tg_h;

  flk_param->input_bit_sel = 4;
  flk_param->offset_y = 20;
  flk_param->crop_y = 20;
  flk_param->noise_thr = 2630;
  flk_param->saturate_thr = 65535;
  flk_param->sgg_val[0] = 16;
  flk_param->sgg_val[1] = 5140;
  flk_param->sgg_val[2] = 7453;
  flk_param->sgg_val[3] = 10794;
  flk_param->sgg_val[4] = 15934;
  flk_param->sgg_val[5] = 22616;
  flk_param->sgg_val[6] = 32382;
  flk_param->sgg_val[7] = 46260;
}

static inline void set_default_ccm_rN(mtk_cam_uapi_meta_raw_stats_cfg* config,
                                      int N) {
  mtk_cam_uapi_regmap_raw_ccm* ccm = nullptr;
  switch (N) {
    case 1:
      config->prot.ccm_r1_enable = 1;
      ccm = &config->prot.ccm_r1;
      break;
    case 2:
      config->prot.ccm_r2_enable = 1;
      ccm = &config->prot.ccm_r2;
      break;
    case 3:
      config->prot.ccm_r3_enable = 1;
      ccm = &config->prot.ccm_r3;
      break;
  }
  assert(ccm);

  // default from coda
  ccm->CCM_CNV_1.Raw = 0x200;
  ccm->CCM_CNV_2.Raw = 0x0;
  ccm->CCM_CNV_3.Raw = 0x2000000;
  ccm->CCM_CNV_4.Raw = 0x0;
  ccm->CCM_CNV_5.Raw = 0x0;
  ccm->CCM_CNV_6.Raw = 0x200;
  ccm->CCM_CTRL.Raw = 0x9;
  ccm->CCM_CFC_CTRL1.Raw = 0xfdf0020;
  ccm->CCM_CFC_CTRL2.Raw = 0x1ce729ce;
}

static inline void set_default_g2c_rN(mtk_cam_uapi_meta_raw_stats_cfg* config,
                                      int N) {
  mtk_cam_uapi_regmap_raw_g2c* g2c = nullptr;

  switch (N) {
    case 1:
      config->prot.g2c_r1_enable = 1;
      g2c = &config->prot.g2c_r1;
      break;
    case 2:
      config->prot.g2c_r2_enable = 1;
      g2c = &config->prot.g2c_r2;
      break;
    case 3:
      config->prot.g2c_r3_enable = 1;
      g2c = &config->prot.g2c_r3;
      break;
  }
  assert(g2c);

  // default from coda
  g2c->G2C_CONV_0A.Raw = 0x12d0099;
  g2c->G2C_CONV_0B.Raw = 0x3a;
  g2c->G2C_CONV_1A.Raw = 0x75607aa;
  g2c->G2C_CONV_1B.Raw = 0x100;
  g2c->G2C_CONV_2A.Raw = 0x72a0100;
  g2c->G2C_CONV_2B.Raw = 0x7d6;
}

static inline void set_default_tcy_rN(mtk_cam_uapi_meta_raw_stats_cfg* config,
                                      int N) {
  mtk_cam_uapi_regmap_raw_tcy* tcy = nullptr;
  switch (N) {
    case 1:
      config->prot.tcy_r1_enable = 1;
      tcy = &config->prot.tcy_r1;
      break;
    case 2:
      config->prot.tcy_r2_enable = 1;
      tcy = &config->prot.tcy_r2;
      break;
  }
  assert(tcy);

  tcy->TCY_TC_G1.Raw = 0x200010;
  tcy->TCY_TC_G2.Raw = 0x400030;
  tcy->TCY_TC_G3.Raw = 0x600050;
  tcy->TCY_TC_G4.Raw = 0x800070;
  tcy->TCY_TC_G5.Raw = 0xa00090;
  tcy->TCY_TC_G6.Raw = 0xc000b0;
  tcy->TCY_TC_G7.Raw = 0xe000d0;
  tcy->TCY_TC_G8.Raw = 0x10000f0;
  tcy->TCY_TC_G9.Raw = 0x1200110;
  tcy->TCY_TC_G10.Raw = 0x1400130;
  tcy->TCY_TC_G11.Raw = 0x1600150;
  tcy->TCY_TC_G12.Raw = 0x1800170;
  tcy->TCY_TC_G13.Raw = 0x1a00190;
  tcy->TCY_TC_G14.Raw = 0x1c001b0;
  tcy->TCY_TC_G15.Raw = 0x1e001d0;
  tcy->TCY_TC_G16.Raw = 0x20001f0;
  tcy->TCY_TC_G17.Raw = 0x2200210;
  tcy->TCY_TC_G18.Raw = 0x2400230;
  tcy->TCY_TC_G19.Raw = 0x2600250;
  tcy->TCY_TC_G20.Raw = 0x2800270;
  tcy->TCY_TC_G21.Raw = 0x2a00290;
  tcy->TCY_TC_G22.Raw = 0x2c002b0;
  tcy->TCY_TC_G23.Raw = 0x2e002d0;
  tcy->TCY_TC_G24.Raw = 0x30002f0;
  tcy->TCY_TC_G25.Raw = 0x3200310;
  tcy->TCY_TC_G26.Raw = 0x3400330;
  tcy->TCY_TC_G27.Raw = 0x3600350;
  tcy->TCY_TC_G28.Raw = 0x3800370;
  tcy->TCY_TC_G29.Raw = 0x3a00390;
  tcy->TCY_TC_G30.Raw = 0x3c003b0;
  tcy->TCY_TC_G31.Raw = 0x3e003d0;
  tcy->TCY_TC_G32.Raw = 0x40003f0;
  tcy->TCY_GAIN.Raw = 0x1010;
}

static inline void set_default_drzh2n_rN(
    mtk_cam_uapi_meta_raw_stats_cfg* config,
    int N) {
  struct mtk_cam_uapi_drzh2n_param_prot* drzh2n = nullptr;

  switch (N) {
    case 1:
      config->prot.drzh2n_r1_tuning_enable = 1;
      drzh2n = &config->prot.drzh2n_r1_param;
      break;
    case 2:
      config->prot.drzh2n_r2_tuning_enable = 1;
      drzh2n = &config->prot.drzh2n_r2_param;
      break;
    case 3:
      config->prot.drzh2n_r3_tuning_enable = 1;
      drzh2n = &config->prot.drzh2n_r3_param;
      break;
    case 4:
      config->prot.drzh2n_r4_tuning_enable = 1;
      drzh2n = &config->prot.drzh2n_r4_param;
      break;
    case 5:
      config->prot.drzh2n_r5_tuning_enable = 1;
      drzh2n = &config->prot.drzh2n_r5_param;
      break;
    case 6:
      config->prot.drzh2n_r6_tuning_enable = 1;
      drzh2n = &config->prot.drzh2n_r6_param;
      break;
    case 7:
      config->prot.drzh2n_r7_tuning_enable = 1;
      drzh2n = &config->prot.drzh2n_r7_param;
      break;
    case 8:
      config->prot.drzh2n_r8_tuning_enable = 1;
      drzh2n = &config->prot.drzh2n_r8_param;
      break;
  }
  assert(drzh2n);

  // default from coda
  drzh2n->drzh2n_vert_tbl_sel = 2;
  drzh2n->drzh2n_hori_tbl_sel = 2;
}

static inline void set_default_drzs8t_rN(
    mtk_cam_uapi_meta_raw_stats_cfg* config,
    int N) {
  struct mtk_cam_uapi_drzs8t_param_prot* drzs8t = nullptr;

  switch (N) {
    case 1:
      config->prot.drzs8t_r1_tuning_enable = 1;
      drzs8t = &config->prot.drzs8t_r1_param;
      break;
    case 2:
      config->prot.drzs8t_r2_tuning_enable = 1;
      drzs8t = &config->prot.drzs8t_r2_param;
      break;
  }
  assert(drzs8t);

  drzs8t->tbl_shift = 0;
  drzs8t->tbl_min = 0;
}

static inline void set_default_drzs4n_rN(
    mtk_cam_uapi_meta_raw_stats_cfg* config,
    int N) {
  struct mtk_cam_uapi_drzs4n_param_prot* drzs4n = nullptr;

  switch (N) {
    case 1:
      config->prot.drzs4n_r1_tuning_enable = 1;
      drzs4n = &config->prot.drzs4n_r1_param;
      break;
    case 2:
      config->prot.drzs4n_r2_tuning_enable = 1;
      drzs4n = &config->prot.drzs4n_r2_param;
      break;
    case 3:
      config->prot.drzs4n_r3_tuning_enable = 1;
      drzs4n = &config->prot.drzs4n_r3_param;
      break;
  }
  assert(drzs4n);

  // default from coda
  drzs4n->drzs4n_vert_tbl_sel = 1;
  drzs4n->drzs4n_hori_tbl_sel = 1;
}
#endif
#endif  // HW_SENSOR_SAL_MGR_META_DEFAULT_H_
