/* Copyright Statement:
 *
 * This software/firmware and related documentation ("MediaTek Software") are
 * protected under relevant copyright laws. The information contained herein
 * is confidential and proprietary to MediaTek Inc. and/or its licensors.
 * Without the prior written permission of MediaTek inc. and/or its licensors,
 * any reproduction, modification, use or disclosure of MediaTek Software,
 * and information contained herein, in whole or in part, shall be strictly
 * prohibited.
 */
/* MediaTek Inc. (C) 2020. All rights reserved.
 *
 * BY OPENING THIS FILE, RECEIVER HEREBY UNEQUIVOCALLY ACKNOWLEDGES AND AGREES
 * THAT THE SOFTWARE/FIRMWARE AND ITS DOCUMENTATIONS ("MEDIATEK SOFTWARE")
 * RECEIVED FROM MEDIATEK AND/OR ITS REPRESENTATIVES ARE PROVIDED TO RECEIVER ON
 * AN "AS-IS" BASIS ONLY. MEDIATEK EXPRESSLY DISCLAIMS ANY AND ALL WARRANTIES,
 * EXPRESS OR IMPLIED, INCLUDING BUT NOT LIMITED TO THE IMPLIED WARRANTIES OF
 * MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE OR NONINFRINGEMENT.
 * NEITHER DOES MEDIATEK PROVIDE ANY WARRANTY WHATSOEVER WITH RESPECT TO THE
 * SOFTWARE OF ANY THIRD PARTY WHICH MAY BE USED BY, INCORPORATED IN, OR
 * SUPPLIED WITH THE MEDIATEK SOFTWARE, AND RECEIVER AGREES TO LOOK ONLY TO SUCH
 * THIRD PARTY FOR ANY WARRANTY CLAIM RELATING THERETO. RECEIVER EXPRESSLY
 * ACKNOWLEDGES THAT IT IS RECEIVER'S SOLE RESPONSIBILITY TO OBTAIN FROM ANY
 * THIRD PARTY ALL PROPER LICENSES CONTAINED IN MEDIATEK SOFTWARE. MEDIATEK
 * SHALL ALSO NOT BE RESPONSIBLE FOR ANY MEDIATEK SOFTWARE RELEASES MADE TO
 * RECEIVER'S SPECIFICATION OR TO CONFORM TO A PARTICULAR STANDARD OR OPEN
 * FORUM. RECEIVER'S SOLE AND EXCLUSIVE REMEDY AND MEDIATEK'S ENTIRE AND
 * CUMULATIVE LIABILITY WITH RESPECT TO THE MEDIATEK SOFTWARE RELEASED HEREUNDER
 * WILL BE, AT MEDIATEK'S OPTION, TO REVISE OR REPLACE THE MEDIATEK SOFTWARE AT
 * ISSUE, OR REFUND ANY SOFTWARE LICENSE FEES OR SERVICE CHARGE PAID BY RECEIVER
 * TO MEDIATEK FOR SUCH MEDIATEK SOFTWARE AT ISSUE.
 *
 * The following software/firmware and/or related documentation ("MediaTek
 * Software") have been modified by MediaTek Inc. All revisions are subject to
 * any receiver's applicable license agreements with MediaTek Inc.
 */

#define LOG_TAG "ISPHAL_GTEST_RULE"

#include <aaa/isphal/testISP/isphal_gtest/mt6983/checkRule.h>
#include <mtkcam-interfaces/utils/std/ULog.h>

// meta buffer
#include <camsys/mtk_cam_metabuf.h>
#include <imgsys/mtk_img_metabuf.h>

#include <EFeature_string.h>
#include <EStage_string.h>

// 3a data pool
#include <IISP3ADataPool.h>

// C std
#include <stdio.h>
#include <stdlib.h>

// C++ std
#include <iostream>
#include <string>
#include <memory>
#include <tuple>
#include <vector>
#include <deque>

#define DUMP_FOLDER "/data/vendor/camera_dump/"

CAM_ULOG_DECLARE_MODULE_ID(MOD_HALISP_BASIC);

#define CHECK_RULE_LOGD(FMT, ARG...)       \
  do {                                       \
    CAM_ULOGMD(FMT "\n", ##ARG);             \
  } while (0)

#define CHECK_RULE_LOGW(FMT, ARG...)       \
  do {                                       \
    CAM_ULOGMW("warning:" FMT "\n", ##ARG);  \
  } while (0)

#define CHECK_RULE_LOGE(FMT, ARG...)       \
  do {                                       \
    CAM_ULOGME("error: " FMT "\n", ##ARG);   \
  } while (0)

#define CHECK_RULE_LOGD_IF(EN, FMT, ARG...)\
  do {                                       \
    if (EN) {                                \
      CAM_ULOGMD(FMT "\n", ##ARG);           \
    }                                        \
  } while (0)

#define TWOCOM_2_DEC(X) ((X < 1024)?X:(-1*(2048-X)))
#define GGM_SIZE (256)
#define BCE_CURVE(X) tnc_d1.TNC_BCE_CURVE_LUT[X]

// Check Rules
int32_t CheckEnableCamsys(const mtk_cam_uapi_meta_raw_stats_cfg &meta) {
  int32_t ret = -1;
  if (meta.prot.drzh2n_r1_tuning_enable ||
      meta.prot.drzh2n_r2_tuning_enable ||
      meta.prot.drzh2n_r3_tuning_enable ||
      meta.prot.drzh2n_r4_tuning_enable ||
      meta.prot.drzh2n_r5_tuning_enable ||
      meta.prot.drzh2n_r6_tuning_enable ||
      meta.prot.drzh2n_r7_tuning_enable ||
      meta.prot.drzh2n_r8_tuning_enable ||
      meta.prot.drzs4n_r1_tuning_enable ||
      meta.prot.drzs4n_r2_tuning_enable ||
      meta.prot.drzs4n_r3_tuning_enable ||
      meta.prot.dm_tuning_enable ||
      meta.prot.drzs8t_r1_tuning_enable ||
      meta.prot.drzs8t_r2_tuning_enable ||
      meta.prot.ggm_r1_tuning_enable ||
      meta.prot.ggm_r2_tuning_enable ||
      meta.prot.ggm_r3_tuning_enable ||
      meta.prot.qrm_tuning_enable ||
      meta.prot.bpc_r1_enable ||
      meta.prot.bpc_r2_enable ||
      meta.prot.bpc_r3_enable ||
      meta.prot.ccm_r1_enable ||
      meta.prot.ccm_r2_enable ||
      meta.prot.ccm_r3_enable ||
      meta.prot.fus_enable ||
      meta.prot.g2c_r1_enable ||
      meta.prot.g2c_r2_enable ||
      meta.prot.g2c_r3_enable ||
      meta.prot.hlr_enable ||
      meta.prot.lsc_enable ||
      meta.prot.ltm_enable ||
      meta.prot.ltms_enable ||
      meta.prot.obc_r1_enable ||
      meta.prot.obc_r2_enable ||
      meta.prot.obc_r3_enable ||
      meta.prot.qbpc_enable ||
      meta.prot.tcy_r1_enable ||
      meta.prot.tcy_r2_enable ||
      meta.prot.tcy_r3_enable ||
      meta.prot.tncs_r1_enable) {
    ret = 0;
  }
  CHECK_RULE_LOGD("[%s] ret(%d) "
    "drzh2n_r1_tuning_enable(%d) "
    "drzh2n_r2_tuning_enable(%d) "
    "drzh2n_r3_tuning_enable(%d) "
    "drzh2n_r4_tuning_enable(%d) "
    "drzh2n_r5_tuning_enable(%d) "
    "drzh2n_r6_tuning_enable(%d) "
    "drzh2n_r7_tuning_enable(%d) "
    "drzh2n_r8_tuning_enable(%d) "
    "drzs4n_r1_tuning_enable(%d) "
    "drzs4n_r2_tuning_enable(%d) "
    "drzs4n_r3_tuning_enable(%d) "
    "dm_tuning_enable(%d) "
    "drzs8t_r1_tuning_enable(%d) "
    "drzs8t_r2_tuning_enable(%d) "
    "ggm_r1_tuning_enable(%d) "
    "ggm_r2_tuning_enable(%d) "
    "ggm_r3_tuning_enable(%d) "
    "qrm_tuning_enable(%d) "
    "bpc_r1_enable(%d) "
    "bpc_r2_enable(%d) "
    "bpc_r3_enable(%d) "
    "ccm_r1_enable(%d) "
    "ccm_r2_enable(%d) "
    "ccm_r3_enable(%d) "
    "fus_enable(%d) "
    "g2c_r1_enable(%d) "
    "g2c_r2_enable(%d) "
    "g2c_r3_enable(%d) "
    "hlr_enable(%d) "
    "lsc_enable(%d) "
    "ltm_enable(%d) "
    "ltms_enable(%d) "
    "obc_r1_enable(%d) "
    "obc_r2_enable(%d) "
    "obc_r3_enable(%d) "
    "qbpc_enable(%d) "
    "tcy_r1_enable(%d) "
    "tcy_r2_enable(%d) "
    "tcy_r3_enable(%d) "
    "tncs_r1_enable(%d) ",
    __FUNCTION__, ret,
    meta.prot.drzh2n_r1_tuning_enable,
    meta.prot.drzh2n_r2_tuning_enable,
    meta.prot.drzh2n_r3_tuning_enable,
    meta.prot.drzh2n_r4_tuning_enable,
    meta.prot.drzh2n_r5_tuning_enable,
    meta.prot.drzh2n_r6_tuning_enable,
    meta.prot.drzh2n_r7_tuning_enable,
    meta.prot.drzh2n_r8_tuning_enable,
    meta.prot.drzs4n_r1_tuning_enable,
    meta.prot.drzs4n_r2_tuning_enable,
    meta.prot.drzs4n_r3_tuning_enable,
    meta.prot.dm_tuning_enable,
    meta.prot.drzs8t_r1_tuning_enable,
    meta.prot.drzs8t_r2_tuning_enable,
    meta.prot.ggm_r1_tuning_enable,
    meta.prot.ggm_r2_tuning_enable,
    meta.prot.ggm_r3_tuning_enable,
    meta.prot.qrm_tuning_enable,
    meta.prot.bpc_r1_enable,
    meta.prot.bpc_r2_enable,
    meta.prot.bpc_r3_enable,
    meta.prot.ccm_r1_enable,
    meta.prot.ccm_r2_enable,
    meta.prot.ccm_r3_enable,
    meta.prot.fus_enable,
    meta.prot.g2c_r1_enable,
    meta.prot.g2c_r2_enable,
    meta.prot.g2c_r3_enable,
    meta.prot.hlr_enable,
    meta.prot.lsc_enable,
    meta.prot.ltm_enable,
    meta.prot.ltms_enable,
    meta.prot.obc_r1_enable,
    meta.prot.obc_r2_enable,
    meta.prot.obc_r3_enable,
    meta.prot.qbpc_enable,
    meta.prot.tcy_r1_enable,
    meta.prot.tcy_r2_enable,
    meta.prot.tcy_r3_enable,
    meta.prot.tncs_r1_enable);
  return ret;
}

int32_t CheckEnableImgsys(const mtk_img_uapi_meta_raw_stats_cfg &meta,
                          const NSIspTuning::EStage_T &stage) {
  int32_t ret = -1;
  // skip check stage
  // ME_3PASS_MM only do calculation
  if (stage == NSIspTuning::EStage_ME_3PASS_MM) {
    return 0;
  }
  if (meta.prot.dm_t1_tuning_enable ||
      meta.prot.drz8t_p1a_tuning_enable ||
      meta.prot.drz8t_p1b_tuning_enable ||
      meta.prot.drzh2n_t1_tuning_enable ||
      meta.prot.drzh2n_t2_tuning_enable ||
      meta.prot.drzh2n_t3_tuning_enable ||
      meta.prot.drzh2n_t4_tuning_enable ||
      meta.prot.drzh2n_t5_tuning_enable ||
      meta.prot.drzh2n_t6_tuning_enable ||
      meta.prot.drzh2n_t7_tuning_enable ||
      meta.prot.drzh2n_t8_tuning_enable ||
      meta.prot.drzh2n_t9_tuning_enable ||
      meta.prot.drzh2n_d1_tuning_enable ||
      meta.prot.drzs4n_t1_tuning_enable ||
      meta.prot.drzs8t_d1_tuning_enable ||
      meta.prot.drzs8t_t1_tuning_enable ||
      meta.prot.ggm_t1_tuning_enable ||
      meta.prot.qrm_t1_tuning_enable ||
      meta.prot.rec_d1_tuning_enable ||
      meta.prot.tncs_t1_tuning_enable ||
      meta.prot.tncs_d1_tuning_enable ||
      meta.prot.urz6t_p1a_tuning_enable ||
      meta.prot.urz6t_p1b_tuning_enable ||
      meta.prot.traw_tuning_enable ||
      meta.prot.bpc_t1_enable ||
      meta.prot.c2g_t1_enable ||
      meta.prot.ccm_t1_enable ||
      meta.prot.g2cx_t1_enable ||
      meta.prot.hlr_t1_enable ||
      meta.prot.iggm_t1_enable ||
      meta.prot.lsc_t1_enable ||
      meta.prot.ltm_t1_enable ||
      meta.prot.obc_t1_enable ||
      meta.prot.qbpc_t1_enable ||
      meta.prot.tcy_t1_enable ||
      meta.prot.tcy_t2_enable ||
      meta.prot.tcy_t3_enable ||
      meta.prot.tcy_t4_enable ||
      meta.prot.dip_tuning_enable ||
      meta.prot.aks_d1_enable ||
      meta.prot.cnr_d1_enable ||
      meta.prot.ee_d1_enable ||
      meta.prot.hpx_d1_enable ||
      meta.prot.hpx_d2_enable ||
      meta.prot.ndg_d1_enable ||
      meta.prot.snrs_d1_enable ||
      meta.prot.snr_d1_enable ||
      meta.prot.tcy_d1_enable ||
      meta.prot.tcy_d2_enable ||
      meta.prot.tncsc_d1_enable ||
      meta.prot.tnc_d1_enable ||
      meta.prot.tnr_d1_enable ||
      meta.prot.pq_dip_tuning_enable ||
      meta.prot.tcc_p1a_enable ||
      meta.prot.tcc_p1b_enable ||
      meta.prot.tdshp_p1a_enable ||
      meta.prot.tdshp_p1b_enable ||
      meta.prot.me_e1_enable ||
      meta.prot.wpe_e1a_enable ||
      meta.prot.wpe_e1b_enable ||
      meta.prot.wpe_e1c_enable) {
    ret = 0;
  }
  CHECK_RULE_LOGD("[%s] ret(%d) "
    "dm_t1_tuning_enable(%d) "
    "drz8t_p1a_tuning_enable(%d) "
    "drz8t_p1b_tuning_enable(%d) "
    "drzh2n_t1_tuning_enable(%d) "
    "drzh2n_t2_tuning_enable(%d) "
    "drzh2n_t3_tuning_enable(%d) "
    "drzh2n_t4_tuning_enable(%d) "
    "drzh2n_t5_tuning_enable(%d) "
    "drzh2n_t6_tuning_enable(%d) "
    "drzh2n_t7_tuning_enable(%d) "
    "drzh2n_t8_tuning_enable(%d) "
    "drzh2n_t9_tuning_enable(%d) "
    "drzh2n_d1_tuning_enable(%d) "
    "drzs4n_t1_tuning_enable(%d) "
    "drzs8t_d1_tuning_enable(%d) "
    "drzs8t_t1_tuning_enable(%d) "
    "ggm_t1_tuning_enable(%d) "
    "qrm_t1_tuning_enable(%d) "
    "rec_d1_tuning_enable(%d) "
    "tncs_t1_tuning_enable(%d) "
    "tncs_d1_tuning_enable(%d) "
    "urz6t_p1a_tuning_enable(%d) "
    "urz6t_p1b_tuning_enable(%d) "
    "traw_tuning_enable(%d) "
    "bpc_t1_enable(%d) "
    "c2g_t1_enable(%d) "
    "ccm_t1_enable(%d) "
    "g2cx_t1_enable(%d) "
    "hlr_t1_enable(%d) "
    "iggm_t1_enable(%d) "
    "lsc_t1_enable(%d) "
    "ltm_t1_enable(%d) "
    "obc_t1_enable(%d) "
    "qbpc_t1_enable(%d) "
    "tcy_t1_enable(%d) "
    "tcy_t2_enable(%d) "
    "tcy_t3_enable(%d) "
    "tcy_t4_enable(%d) "
    "dip_tuning_enable(%d) "
    "aks_d1_enable(%d) "
    "cnr_d1_enable(%d) "
    "ee_d1_enable(%d) "
    "hpx_d1_enable(%d) "
    "hpx_d2_enable(%d) "
    "ndg_d1_enable(%d) "
    "snrs_d1_enable(%d) "
    "snr_d1_enable(%d) "
    "tcy_d1_enable(%d) "
    "tcy_d2_enable(%d) "
    "tncsc_d1_enable(%d) "
    "tnc_d1_enable(%d) "
    "tnr_d1_enable(%d) "
    "pq_dip_tuning_enable(%d) "
    "tcc_p1a_enable(%d) "
    "tcc_p1b_enable(%d) "
    "tdshp_p1a_enable(%d) "
    "tdshp_p1b_enable(%d) "
    "me_e1_enable(%d) "
    "wpe_e1a_enable(%d) "
    "wpe_e1b_enable(%d) "
    "wpe_e1c_enable(%d) ",
    __FUNCTION__, ret,
    meta.prot.dm_t1_tuning_enable,
    meta.prot.drz8t_p1a_tuning_enable,
    meta.prot.drz8t_p1b_tuning_enable,
    meta.prot.drzh2n_t1_tuning_enable,
    meta.prot.drzh2n_t2_tuning_enable,
    meta.prot.drzh2n_t3_tuning_enable,
    meta.prot.drzh2n_t4_tuning_enable,
    meta.prot.drzh2n_t5_tuning_enable,
    meta.prot.drzh2n_t6_tuning_enable,
    meta.prot.drzh2n_t7_tuning_enable,
    meta.prot.drzh2n_t8_tuning_enable,
    meta.prot.drzh2n_t9_tuning_enable,
    meta.prot.drzh2n_d1_tuning_enable,
    meta.prot.drzs4n_t1_tuning_enable,
    meta.prot.drzs8t_d1_tuning_enable,
    meta.prot.drzs8t_t1_tuning_enable,
    meta.prot.ggm_t1_tuning_enable,
    meta.prot.qrm_t1_tuning_enable,
    meta.prot.rec_d1_tuning_enable,
    meta.prot.tncs_t1_tuning_enable,
    meta.prot.tncs_d1_tuning_enable,
    meta.prot.urz6t_p1a_tuning_enable,
    meta.prot.urz6t_p1b_tuning_enable,
    meta.prot.traw_tuning_enable,
    meta.prot.bpc_t1_enable,
    meta.prot.c2g_t1_enable,
    meta.prot.ccm_t1_enable,
    meta.prot.g2cx_t1_enable,
    meta.prot.hlr_t1_enable,
    meta.prot.iggm_t1_enable,
    meta.prot.lsc_t1_enable,
    meta.prot.ltm_t1_enable,
    meta.prot.obc_t1_enable,
    meta.prot.qbpc_t1_enable,
    meta.prot.tcy_t1_enable,
    meta.prot.tcy_t2_enable,
    meta.prot.tcy_t3_enable,
    meta.prot.tcy_t4_enable,
    meta.prot.dip_tuning_enable,
    meta.prot.aks_d1_enable,
    meta.prot.cnr_d1_enable,
    meta.prot.ee_d1_enable,
    meta.prot.hpx_d1_enable,
    meta.prot.hpx_d2_enable,
    meta.prot.ndg_d1_enable,
    meta.prot.snrs_d1_enable,
    meta.prot.snr_d1_enable,
    meta.prot.tcy_d1_enable,
    meta.prot.tcy_d2_enable,
    meta.prot.tncsc_d1_enable,
    meta.prot.tnc_d1_enable,
    meta.prot.tnr_d1_enable,
    meta.prot.pq_dip_tuning_enable,
    meta.prot.tcc_p1a_enable,
    meta.prot.tcc_p1b_enable,
    meta.prot.tdshp_p1a_enable,
    meta.prot.tdshp_p1b_enable,
    meta.prot.me_e1_enable,
    meta.prot.wpe_e1a_enable,
    meta.prot.wpe_e1b_enable,
    meta.prot.wpe_e1c_enable);
  return ret;
}

// Camsys Tuning Parts

int32_t CheckTuningCamsysBPC(const mtk_cam_uapi_meta_raw_stats_cfg &meta) {
  int32_t ret = 0;
  if (meta.prot.bpc_r1_enable) {
    if (meta.prot.bpc_r1.BPC_BPC_IN_TH_2.bits.BPC_BPC_TH_XA >
        meta.prot.bpc_r1.BPC_BPC_IN_TH_3.bits.BPC_BPC_TH_XB) {
      ret = -1;
    }
    if (meta.prot.bpc_r1.BPC_BPC_IN_TH_4.bits.BPC_BPC_DK_TH_XA >
        meta.prot.bpc_r1.BPC_BPC_IN_TH_4.bits.BPC_BPC_DK_TH_XB) {
      ret = -1;
    }
    if (meta.prot.bpc_r1.BPC_BPC_C_TH_2.bits.BPC_BPC_C_TH_XA >
        meta.prot.bpc_r1.BPC_BPC_C_TH_3.bits.BPC_BPC_C_TH_XB) {
      ret = -1;
    }
  }
  if (ret != 0) {
    printf("\t\t\tCheck BPC_R1 FAIL\n");
  }
  if (meta.prot.bpc_r2_enable) {
    if (meta.prot.bpc_r2.BPC_BPC_IN_TH_2.bits.BPC_BPC_TH_XA >
        meta.prot.bpc_r2.BPC_BPC_IN_TH_3.bits.BPC_BPC_TH_XB) {
      ret = -1;
    }
    if (meta.prot.bpc_r2.BPC_BPC_IN_TH_4.bits.BPC_BPC_DK_TH_XA >
        meta.prot.bpc_r2.BPC_BPC_IN_TH_4.bits.BPC_BPC_DK_TH_XB) {
      ret = -1;
    }
    if (meta.prot.bpc_r2.BPC_BPC_C_TH_2.bits.BPC_BPC_C_TH_XA >
        meta.prot.bpc_r2.BPC_BPC_C_TH_3.bits.BPC_BPC_C_TH_XB) {
      ret = -1;
    }
  }
  if (ret != 0) {
    printf("\t\t\tCheck BPC_R2 FAIL\n");
  }
  if (meta.prot.bpc_r3_enable) {
    if (meta.prot.bpc_r3.BPC_BPC_IN_TH_2.bits.BPC_BPC_TH_XA >
        meta.prot.bpc_r3.BPC_BPC_IN_TH_3.bits.BPC_BPC_TH_XB) {
      ret = -1;
    }
    if (meta.prot.bpc_r3.BPC_BPC_IN_TH_4.bits.BPC_BPC_DK_TH_XA >
        meta.prot.bpc_r3.BPC_BPC_IN_TH_4.bits.BPC_BPC_DK_TH_XB) {
      ret = -1;
    }
    if (meta.prot.bpc_r3.BPC_BPC_C_TH_2.bits.BPC_BPC_C_TH_XA >
        meta.prot.bpc_r3.BPC_BPC_C_TH_3.bits.BPC_BPC_C_TH_XB) {
      ret = -1;
    }
  }
  if (ret != 0) {
    printf("\t\t\tCheck BPC_R3 FAIL\n");
  }
  return ret;
}

int32_t CheckTuningCamsysDM(const mtk_cam_uapi_meta_raw_stats_cfg &meta) {
  int32_t ret = 0;
  if (meta.prot.dm_tuning_enable) {
    if ((meta.prot.dm_r1.DM_DSB.bits.DM_FL_MODE == 1) &&
        (meta.prot.dm_r1.DM_DSB.bits.DM_SL_RAT != 16)) {
      printf("\n\n DM_FL_MODE(%d) DM_SL_RAT(%d) \n\n",
        meta.prot.dm_r1.DM_DSB.bits.DM_FL_MODE,
        meta.prot.dm_r1.DM_DSB.bits.DM_SL_RAT);
      ret = -1;
    }
    if ((meta.prot.dm_r1.DM_DSB.bits.DM_FL_MODE != 1) &&
        (meta.prot.dm_r1.DM_DSB.bits.DM_SL_RAT != 0)) {
      printf("\n\n DM_FL_MODE(%d) DM_SL_RAT(%d) \n\n",
        meta.prot.dm_r1.DM_DSB.bits.DM_FL_MODE,
        meta.prot.dm_r1.DM_DSB.bits.DM_SL_RAT);
      ret = -1;
    }
    if ((meta.prot.dm_r1.DM_DSB.bits.DM_FL_MODE == 1) &&
        (meta.prot.dm_r1.DM_DSB.bits.DM_SC_RAT != 16)) {
      printf("\n\n DM_FL_MODE(%d) DM_SC_RAT(%d) \n\n",
        meta.prot.dm_r1.DM_DSB.bits.DM_FL_MODE,
        meta.prot.dm_r1.DM_DSB.bits.DM_SC_RAT);
      ret = -1;
    }
    if ((meta.prot.dm_r1.DM_DSB.bits.DM_FL_MODE != 1) &&
        (meta.prot.dm_r1.DM_DSB.bits.DM_SC_RAT != 0)) {
      printf("\n\n DM_FL_MODE(%d) DM_SC_RAT(%d) \n\n",
        meta.prot.dm_r1.DM_DSB.bits.DM_FL_MODE,
        meta.prot.dm_r1.DM_DSB.bits.DM_SC_RAT);
      ret = -1;
    }
    if ((meta.prot.dm_r1.DM_RCCC.bits.DM_RCCC_EN == 1) &&
        (meta.prot.dm_r1.DM_INTP_CRS.bits.DM_BIN_MODE != 0)) {
      printf("\n\n DM_RCCC_EN(%d) DM_BIN_MODE(%d) \n\n",
        meta.prot.dm_r1.DM_RCCC.bits.DM_RCCC_EN,
        meta.prot.dm_r1.DM_INTP_CRS.bits.DM_BIN_MODE);
      ret = -1;
    }
  }
  return ret;
}

int32_t CheckTuningCamsysDGN(const mtk_cam_uapi_meta_raw_stats_cfg &meta) {
  int32_t ret = 0;
  if (meta.dgn_enable) {
    if (meta.dgn_param.gain == 0) {
      ret = -1;
    }
  }
  return ret;
}

int32_t CheckTuningCamsysGGM(const mtk_cam_uapi_meta_raw_stats_cfg &meta) {
  int32_t ret = 0;
  if (meta.prot.ggm_r1_tuning_enable) {
    for (int32_t ggm_id = 1; ggm_id < MTK_CAM_UAPI_GGM_LUT; ggm_id++) {
      if (meta.prot.ggm_r1.GGM_LUT[ggm_id-1].bits.GGM_LUT >
          meta.prot.ggm_r1.GGM_LUT[ggm_id].bits.GGM_LUT) {
        ret = -1;
      }
    }
    if (meta.prot.ggm_r1.GGM_LUT[0].bits.GGM_LUT < 0) {
      ret = -1;
    }
    if (meta.prot.ggm_r1.GGM_LUT[MTK_CAM_UAPI_GGM_LUT-1].bits.GGM_LUT > 1024) {
      ret = -1;
    }
    if (meta.prot.ggm_r1.GGM_LUT[MTK_CAM_UAPI_GGM_LUT-1].bits.GGM_LUT >
        meta.prot.ggm_r1.GGM_CTRL.bits.GGM_END_VAR) {
      ret = -1;
    }
  }
  if (meta.prot.ggm_r2_tuning_enable) {
    for (int32_t ggm_id = 1; ggm_id < MTK_CAM_UAPI_GGM_LUT; ggm_id++) {
      if (meta.prot.ggm_r2.GGM_LUT[ggm_id-1].bits.GGM_LUT >
          meta.prot.ggm_r2.GGM_LUT[ggm_id].bits.GGM_LUT) {
        ret = -1;
      }
    }
    if (meta.prot.ggm_r2.GGM_LUT[0].bits.GGM_LUT < 0) {
      ret = -1;
    }
    if (meta.prot.ggm_r2.GGM_LUT[MTK_CAM_UAPI_GGM_LUT-1].bits.GGM_LUT > 1024) {
      ret = -1;
    }
    if (meta.prot.ggm_r2.GGM_LUT[MTK_CAM_UAPI_GGM_LUT-1].bits.GGM_LUT >
        meta.prot.ggm_r2.GGM_CTRL.bits.GGM_END_VAR) {
      ret = -1;
    }
  }
  if (meta.prot.ggm_r3_tuning_enable) {
    for (int32_t ggm_id = 1; ggm_id < MTK_CAM_UAPI_GGM_LUT; ggm_id++) {
      if (meta.prot.ggm_r3.GGM_LUT[ggm_id-1].bits.GGM_LUT >
          meta.prot.ggm_r3.GGM_LUT[ggm_id].bits.GGM_LUT) {
        ret = -1;
      }
    }
    if (meta.prot.ggm_r3.GGM_LUT[0].bits.GGM_LUT < 0) {
      ret = -1;
    }
    if (meta.prot.ggm_r3.GGM_LUT[MTK_CAM_UAPI_GGM_LUT-1].bits.GGM_LUT > 1024) {
      ret = -1;
    }
    if (meta.prot.ggm_r3.GGM_LUT[MTK_CAM_UAPI_GGM_LUT-1].bits.GGM_LUT >
        meta.prot.ggm_r3.GGM_CTRL.bits.GGM_END_VAR) {
      ret = -1;
    }
  }
  return ret;
}

int32_t CheckTuningCamsysG2C(const mtk_cam_uapi_meta_raw_stats_cfg &meta) {
  int32_t ret = 0;
  if (meta.prot.g2c_r1_enable) {
    if ((TWOCOM_2_DEC(meta.prot.g2c_r1.G2C_CONV_0A.bits.G2C_CNV_00) +
         TWOCOM_2_DEC(meta.prot.g2c_r1.G2C_CONV_0A.bits.G2C_CNV_01) +
         TWOCOM_2_DEC(meta.prot.g2c_r1.G2C_CONV_0B.bits.G2C_CNV_02)) != 512) {
      ret = -1;
    }
    if ((TWOCOM_2_DEC(meta.prot.g2c_r1.G2C_CONV_1A.bits.G2C_CNV_10) +
         TWOCOM_2_DEC(meta.prot.g2c_r1.G2C_CONV_1A.bits.G2C_CNV_11) +
         TWOCOM_2_DEC(meta.prot.g2c_r1.G2C_CONV_1B.bits.G2C_CNV_12)) != 0) {
      ret = -1;
    }
    if ((TWOCOM_2_DEC(meta.prot.g2c_r1.G2C_CONV_2A.bits.G2C_CNV_20) +
         TWOCOM_2_DEC(meta.prot.g2c_r1.G2C_CONV_2A.bits.G2C_CNV_21) +
         TWOCOM_2_DEC(meta.prot.g2c_r1.G2C_CONV_2B.bits.G2C_CNV_22)) != 0) {
      ret = -1;
    }
  }
  if (meta.prot.g2c_r2_enable) {
    if ((TWOCOM_2_DEC(meta.prot.g2c_r2.G2C_CONV_0A.bits.G2C_CNV_00) +
         TWOCOM_2_DEC(meta.prot.g2c_r2.G2C_CONV_0A.bits.G2C_CNV_01) +
         TWOCOM_2_DEC(meta.prot.g2c_r2.G2C_CONV_0B.bits.G2C_CNV_02)) != 512) {
      ret = -1;
    }
    if ((TWOCOM_2_DEC(meta.prot.g2c_r2.G2C_CONV_1A.bits.G2C_CNV_10) +
         TWOCOM_2_DEC(meta.prot.g2c_r2.G2C_CONV_1A.bits.G2C_CNV_11) +
         TWOCOM_2_DEC(meta.prot.g2c_r2.G2C_CONV_1B.bits.G2C_CNV_12)) != 0) {
      ret = -1;
    }
    if ((TWOCOM_2_DEC(meta.prot.g2c_r2.G2C_CONV_2A.bits.G2C_CNV_20) +
         TWOCOM_2_DEC(meta.prot.g2c_r2.G2C_CONV_2A.bits.G2C_CNV_21) +
         TWOCOM_2_DEC(meta.prot.g2c_r2.G2C_CONV_2B.bits.G2C_CNV_22)) != 0) {
      ret = -1;
    }
  }
  if (meta.prot.g2c_r3_enable) {
    if ((TWOCOM_2_DEC(meta.prot.g2c_r3.G2C_CONV_0A.bits.G2C_CNV_00) +
         TWOCOM_2_DEC(meta.prot.g2c_r3.G2C_CONV_0A.bits.G2C_CNV_01) +
         TWOCOM_2_DEC(meta.prot.g2c_r3.G2C_CONV_0B.bits.G2C_CNV_02)) != 512) {
      ret = -1;
    }
    if ((TWOCOM_2_DEC(meta.prot.g2c_r3.G2C_CONV_1A.bits.G2C_CNV_10) +
         TWOCOM_2_DEC(meta.prot.g2c_r3.G2C_CONV_1A.bits.G2C_CNV_11) +
         TWOCOM_2_DEC(meta.prot.g2c_r3.G2C_CONV_1B.bits.G2C_CNV_12)) != 0) {
      ret = -1;
    }
    if ((TWOCOM_2_DEC(meta.prot.g2c_r3.G2C_CONV_2A.bits.G2C_CNV_20) +
         TWOCOM_2_DEC(meta.prot.g2c_r3.G2C_CONV_2A.bits.G2C_CNV_21) +
         TWOCOM_2_DEC(meta.prot.g2c_r3.G2C_CONV_2B.bits.G2C_CNV_22)) != 0) {
      ret = -1;
    }
  }
  return ret;
}

int32_t CheckTuningCamsysLTM(const mtk_cam_uapi_meta_raw_stats_cfg &meta) {
  int32_t ret = 0;
  if (meta.prot.ltm_enable) {
    const mtk_cam_uapi_regmap_raw_ltm& ltm_r1 = meta.prot.ltm_r1;
    int32_t ltm_curve_num = ltm_r1.LTM_BLK_NUM.bits.LTM_BLK_X_NUM *
                            ltm_r1.LTM_BLK_NUM.bits.LTM_BLK_Y_NUM;
    for (int32_t curve_id = 0; curve_id < ltm_curve_num; curve_id++) {
      for (int32_t lut_id = 0; lut_id < 16; lut_id++) {
        int base = curve_id * 16;
        if (ltm_r1.LTMTC_CURVE[base+lut_id].bits.LTMTC_TONECURVE_LUT_L >
            ltm_r1.LTMTC_CURVE[base+lut_id].bits.LTMTC_TONECURVE_LUT_H) {
          ret = -1;
          break;
        }
        if (lut_id > 0) {
          if (ltm_r1.LTMTC_CURVE[base+lut_id-1].bits.LTMTC_TONECURVE_LUT_H >
              ltm_r1.LTMTC_CURVE[base+lut_id].bits.LTMTC_TONECURVE_LUT_L) {
            ret = -1;
            break;
          }
        }
      }
      if (ret != 0) {
        break;
      }
    }
  }
  return ret;
}

int32_t CheckTuningCamsys(const mtk_cam_uapi_meta_raw_stats_cfg &meta) {
  int32_t ret = 0;
  if (CheckTuningCamsysBPC(meta) != 0) {
    printf("\t\t\tCheck BPC FAIL\n");
    ret = -1;
  }
  if (CheckTuningCamsysDM(meta) != 0) {
    printf("\t\t\tCheck DM FAIL\n");
    ret = -1;
  }
  if (CheckTuningCamsysDGN(meta) != 0) {
    printf("\t\t\tCheck DGN FAIL\n");
    ret = -1;
  }
  if (CheckTuningCamsysGGM(meta) != 0) {
    printf("\t\t\tCheck GGM FAIL\n");
    ret = -1;
  }
  if (CheckTuningCamsysG2C(meta) != 0) {
    printf("\t\t\tCheck G2C FAIL\n");
    ret = -1;
  }
  if (CheckTuningCamsysLTM(meta) != 0) {
    printf("\t\t\tCheck LTM FAIL\n");
    ret = -1;
  }
  return ret;
}

// Imgsys Tuning Parts

int32_t CheckTuningImgsysBPC(const mtk_img_uapi_meta_raw_stats_cfg &meta) {
  int32_t ret = 0;
  if (meta.prot.bpc_t1_enable) {
    if (meta.prot.bpc_t1.BPC_BPC_IN_TH_2.bits.BPC_BPC_TH_XA >
        meta.prot.bpc_t1.BPC_BPC_IN_TH_3.bits.BPC_BPC_TH_XB) {
      ret = -1;
    }
    if (meta.prot.bpc_t1.BPC_BPC_IN_TH_4.bits.BPC_BPC_DK_TH_XA >
        meta.prot.bpc_t1.BPC_BPC_IN_TH_4.bits.BPC_BPC_DK_TH_XB) {
      ret = -1;
    }
    if (meta.prot.bpc_t1.BPC_BPC_C_TH_2.bits.BPC_BPC_C_TH_XA >
        meta.prot.bpc_t1.BPC_BPC_C_TH_3.bits.BPC_BPC_C_TH_XB) {
      ret = -1;
    }
  }
  return ret;
}

int32_t CheckTuningImgsysDM(const mtk_img_uapi_meta_raw_stats_cfg &meta) {
  int32_t ret = 0;
  if (meta.prot.dm_t1_tuning_enable) {
    if ((meta.prot.dm_t1.DM_DSB.bits.DM_FL_MODE == 1) &&
        (meta.prot.dm_t1.DM_DSB.bits.DM_SL_RAT != 16)) {
      ret = -1;
    }
    if ((meta.prot.dm_t1.DM_DSB.bits.DM_FL_MODE != 1) &&
        (meta.prot.dm_t1.DM_DSB.bits.DM_SL_RAT != 0)) {
      ret = -1;
    }
    if ((meta.prot.dm_t1.DM_DSB.bits.DM_FL_MODE == 1) &&
        (meta.prot.dm_t1.DM_DSB.bits.DM_SC_RAT != 16)) {
      ret = -1;
    }
    if ((meta.prot.dm_t1.DM_DSB.bits.DM_FL_MODE != 1) &&
        (meta.prot.dm_t1.DM_DSB.bits.DM_SC_RAT != 0)) {
      ret = -1;
    }
    if ((meta.prot.dm_t1.DM_RCCC.bits.DM_RCCC_EN == 1) &&
        (meta.prot.dm_t1.DM_INTP_CRS.bits.DM_BIN_MODE != 0)) {
      ret = -1;
    }
  }
  return ret;
}

int32_t CheckTuningImgsysDGN(const mtk_img_uapi_meta_raw_stats_cfg &meta) {
  int32_t ret = 0;
  if (meta.dgn_enable) {
    if (meta.dgn_param.gain == 0) {
      ret = -1;
    }
  }
  return ret;
}

int32_t CheckTuningImgsysGGM(const mtk_img_uapi_meta_raw_stats_cfg &meta) {
  int32_t ret = 0;
  if (meta.prot.ggm_t1_tuning_enable) {
    for (int32_t ggm_id = 1; ggm_id < MTK_CAM_UAPI_GGM_LUT; ggm_id++) {
      if (meta.prot.ggm_t1.GGM_LUT[ggm_id-1].bits.GGM_LUT >
          meta.prot.ggm_t1.GGM_LUT[ggm_id].bits.GGM_LUT) {
        ret = -1;
      }
    }
    if (meta.prot.ggm_t1.GGM_LUT[0].bits.GGM_LUT < 0) {
      ret = -1;
    }
    if (meta.prot.ggm_t1.GGM_LUT[MTK_CAM_UAPI_GGM_LUT-1].bits.GGM_LUT > 1024) {
      ret = -1;
    }
    if (meta.prot.ggm_t1.GGM_LUT[MTK_CAM_UAPI_GGM_LUT-1].bits.GGM_LUT >
        meta.prot.ggm_t1.GGM_CTRL.bits.GGM_END_VAR) {
      ret = -1;
    }
  }
  return ret;
}

int32_t CheckTuningImgsysG2CX(const mtk_img_uapi_meta_raw_stats_cfg &meta) {
  int32_t ret = 0;
  if (meta.prot.g2cx_t1_enable) {
    const mtk_img_uapi_regmap_raw_g2cx& g2cx_t1 = meta.prot.g2cx_t1;
    if ((TWOCOM_2_DEC(g2cx_t1.G2CX_CONV_0A.bits.G2CX_CNV_00) +
         TWOCOM_2_DEC(g2cx_t1.G2CX_CONV_0A.bits.G2CX_CNV_01) +
         TWOCOM_2_DEC(g2cx_t1.G2CX_CONV_0B.bits.G2CX_CNV_02)) != 512) {
      ret = -1;
    }
    if ((TWOCOM_2_DEC(g2cx_t1.G2CX_CONV_1A.bits.G2CX_CNV_10) +
         TWOCOM_2_DEC(g2cx_t1.G2CX_CONV_1A.bits.G2CX_CNV_11) +
         TWOCOM_2_DEC(g2cx_t1.G2CX_CONV_1B.bits.G2CX_CNV_12)) != 0) {
      ret = -1;
    }
    if ((TWOCOM_2_DEC(g2cx_t1.G2CX_CONV_2A.bits.G2CX_CNV_20) +
         TWOCOM_2_DEC(g2cx_t1.G2CX_CONV_2A.bits.G2CX_CNV_21) +
         TWOCOM_2_DEC(g2cx_t1.G2CX_CONV_2B.bits.G2CX_CNV_22)) != 0) {
      ret = -1;
    }
  }
  return ret;
}

int32_t CheckTuningImgsysLTM(const mtk_img_uapi_meta_raw_stats_cfg &meta) {
  int32_t ret = 0;
  if (meta.prot.ltm_t1_enable) {
    const mtk_img_uapi_regmap_raw_ltm& ltm_t1 = meta.prot.ltm_t1;
    int32_t ltm_curve_num = ltm_t1.LTM_BLK_NUM.bits.LTM_BLK_X_NUM *
                            ltm_t1.LTM_BLK_NUM.bits.LTM_BLK_Y_NUM;
    for (int32_t curve_id = 0; curve_id < ltm_curve_num; curve_id++) {
      for (int32_t lut_id = 0; lut_id < 16; lut_id++) {
        int base = curve_id * 16;
        if (ltm_t1.LTMTC_CURVE[base+lut_id].bits.LTMTC_TONECURVE_LUT_L >
            ltm_t1.LTMTC_CURVE[base+lut_id].bits.LTMTC_TONECURVE_LUT_H) {
          ret = -1;
          break;
        }
        if (lut_id > 0) {
          if (ltm_t1.LTMTC_CURVE[base+lut_id-1].bits.LTMTC_TONECURVE_LUT_H >
              ltm_t1.LTMTC_CURVE[base+lut_id].bits.LTMTC_TONECURVE_LUT_L) {
            ret = -1;
            break;
          }
        }
      }
      if (ret != 0) {
        break;
      }
    }
  }
  return ret;
}

int32_t CheckTuningImgsysTNC(const mtk_img_uapi_meta_raw_stats_cfg &meta) {
  int32_t ret = 0;
  if (meta.prot.tnc_d1_enable) {
    const mtk_img_uapi_regmap_raw_tnc& tnc_d1 = meta.prot.tnc_d1;
    // bce curve
    if (tnc_d1.TNC_MODULE_EN.bits.TNC_BCE_EN) {
      int32_t bce_curve_num = tnc_d1.TNC_BCE_BLK_NUM.bits.TNC_BCE_BLK_X_NUM *
                              tnc_d1.TNC_BCE_BLK_NUM.bits.TNC_BCE_BLK_Y_NUM;
      for (int32_t curve_id = 0; curve_id < bce_curve_num; curve_id++) {
        for (int32_t lut_id = 0; lut_id < 8; lut_id++) {
          int base = curve_id * 8;
          if (BCE_CURVE(base+lut_id).bits.TNC_BCE_TONECURVE_0 >
              BCE_CURVE(base+lut_id).bits.TNC_BCE_TONECURVE_1) {
            ret = -1;
            break;
          }
          if (BCE_CURVE(base+lut_id).bits.TNC_BCE_TONECURVE_1 >
              BCE_CURVE(base+lut_id).bits.TNC_BCE_TONECURVE_2) {
            ret = -1;
            break;
          }
          if (lut_id > 0) {
            if (BCE_CURVE(base+lut_id-1).bits.TNC_BCE_TONECURVE_2 >
                BCE_CURVE(base+lut_id).bits.TNC_BCE_TONECURVE_0) {
              ret = -1;
              break;
            }
          }
          // check start point & end point (0~256)
          if (lut_id == 0) {
            if (0 > BCE_CURVE(base+lut_id).bits.TNC_BCE_TONECURVE_0) {
              ret = -1;
              break;
            }
          } else if (lut_id == 7) {
            if (BCE_CURVE(base+lut_id).bits.TNC_BCE_TONECURVE_2 > 1024) {
              ret = -1;
              break;
            }
          }
        }
        if (ret != 0) {
          break;
        }
      }
    }
    // gtm curve
    if (tnc_d1.TNC_MODULE_EN.bits.TNC_GTM_EN) {
      if ((0 > tnc_d1.TNC_GTM_LFTC_Y00.bits.TNC_GTM_LFTC_Y00) ||
          (tnc_d1.TNC_GTM_LFTC_Y00.bits.TNC_GTM_LFTC_Y00 >
           tnc_d1.TNC_GTM_LFTC_Y00.bits.TNC_GTM_LFTC_Y01)) {
        ret = -1;
      }
      if ((256 > tnc_d1.TNC_GTM_LFTC_Y00.bits.TNC_GTM_LFTC_Y01) ||
          (tnc_d1.TNC_GTM_LFTC_Y00.bits.TNC_GTM_LFTC_Y01 >
           tnc_d1.TNC_GTM_LFTC_Y02.bits.TNC_GTM_LFTC_Y02)) {
        ret = -1;
      }
      if ((512 > tnc_d1.TNC_GTM_LFTC_Y02.bits.TNC_GTM_LFTC_Y02) ||
          (tnc_d1.TNC_GTM_LFTC_Y02.bits.TNC_GTM_LFTC_Y02 >
           tnc_d1.TNC_GTM_LFTC_Y02.bits.TNC_GTM_LFTC_Y03)) {
        ret = -1;
      }
      if ((768 > tnc_d1.TNC_GTM_LFTC_Y02.bits.TNC_GTM_LFTC_Y03) ||
          (tnc_d1.TNC_GTM_LFTC_Y02.bits.TNC_GTM_LFTC_Y03 >
           tnc_d1.TNC_GTM_LFTC_Y04.bits.TNC_GTM_LFTC_Y04)) {
        ret = -1;
      }
      if ((1024 > tnc_d1.TNC_GTM_LFTC_Y04.bits.TNC_GTM_LFTC_Y04) ||
          (tnc_d1.TNC_GTM_LFTC_Y04.bits.TNC_GTM_LFTC_Y04 >
           tnc_d1.TNC_GTM_LFTC_Y04.bits.TNC_GTM_LFTC_Y05)) {
        ret = -1;
      }
      if ((1280 > tnc_d1.TNC_GTM_LFTC_Y04.bits.TNC_GTM_LFTC_Y05) ||
          (tnc_d1.TNC_GTM_LFTC_Y04.bits.TNC_GTM_LFTC_Y05 >
           tnc_d1.TNC_GTM_LFTC_Y06.bits.TNC_GTM_LFTC_Y06)) {
        ret = -1;
      }
      if ((1536 > tnc_d1.TNC_GTM_LFTC_Y06.bits.TNC_GTM_LFTC_Y06) ||
          (tnc_d1.TNC_GTM_LFTC_Y06.bits.TNC_GTM_LFTC_Y06 >
           tnc_d1.TNC_GTM_LFTC_Y06.bits.TNC_GTM_LFTC_Y07)) {
        ret = -1;
      }
      if ((1792 > tnc_d1.TNC_GTM_LFTC_Y06.bits.TNC_GTM_LFTC_Y07) ||
          (tnc_d1.TNC_GTM_LFTC_Y06.bits.TNC_GTM_LFTC_Y07 >
           tnc_d1.TNC_GTM_LFTC_Y08.bits.TNC_GTM_LFTC_Y08)) {
        ret = -1;
      }
      if ((2048 > tnc_d1.TNC_GTM_LFTC_Y08.bits.TNC_GTM_LFTC_Y08) ||
          (tnc_d1.TNC_GTM_LFTC_Y08.bits.TNC_GTM_LFTC_Y08 >
           tnc_d1.TNC_GTM_LFTC_Y08.bits.TNC_GTM_LFTC_Y09)) {
        ret = -1;
      }
      if ((2304 > tnc_d1.TNC_GTM_LFTC_Y08.bits.TNC_GTM_LFTC_Y09) ||
          (tnc_d1.TNC_GTM_LFTC_Y08.bits.TNC_GTM_LFTC_Y09 >
           tnc_d1.TNC_GTM_LFTC_Y10.bits.TNC_GTM_LFTC_Y10)) {
        ret = -1;
      }
      if ((2560 > tnc_d1.TNC_GTM_LFTC_Y10.bits.TNC_GTM_LFTC_Y10) ||
          (tnc_d1.TNC_GTM_LFTC_Y10.bits.TNC_GTM_LFTC_Y10 >
           tnc_d1.TNC_GTM_LFTC_Y10.bits.TNC_GTM_LFTC_Y11)) {
        ret = -1;
      }
      if ((2816 > tnc_d1.TNC_GTM_LFTC_Y10.bits.TNC_GTM_LFTC_Y11) ||
          (tnc_d1.TNC_GTM_LFTC_Y10.bits.TNC_GTM_LFTC_Y11 >
           tnc_d1.TNC_GTM_LFTC_Y12.bits.TNC_GTM_LFTC_Y12)) {
        ret = -1;
      }
      if ((3072 > tnc_d1.TNC_GTM_LFTC_Y12.bits.TNC_GTM_LFTC_Y12) ||
          (tnc_d1.TNC_GTM_LFTC_Y12.bits.TNC_GTM_LFTC_Y12 >
           tnc_d1.TNC_GTM_LFTC_Y12.bits.TNC_GTM_LFTC_Y13)) {
        ret = -1;
      }
      if ((3328 > tnc_d1.TNC_GTM_LFTC_Y12.bits.TNC_GTM_LFTC_Y13) ||
          (tnc_d1.TNC_GTM_LFTC_Y12.bits.TNC_GTM_LFTC_Y13 >
           tnc_d1.TNC_GTM_LFTC_Y14.bits.TNC_GTM_LFTC_Y14)) {
        ret = -1;
      }
      if ((3584 > tnc_d1.TNC_GTM_LFTC_Y14.bits.TNC_GTM_LFTC_Y14) ||
          (tnc_d1.TNC_GTM_LFTC_Y14.bits.TNC_GTM_LFTC_Y14 >
           tnc_d1.TNC_GTM_LFTC_Y14.bits.TNC_GTM_LFTC_Y15)) {
        ret = -1;
      }
      if ((3840 > tnc_d1.TNC_GTM_LFTC_Y14.bits.TNC_GTM_LFTC_Y15) ||
          (tnc_d1.TNC_GTM_LFTC_Y14.bits.TNC_GTM_LFTC_Y15 >
           tnc_d1.TNC_GTM_LFTC_Y16.bits.TNC_GTM_LFTC_Y16)) {
        ret = -1;
      }
      if ((4095 > tnc_d1.TNC_GTM_LFTC_Y16.bits.TNC_GTM_LFTC_Y16)) {
        ret = -1;
      }
    }
    // ggm curve
    if (tnc_d1.TNC_MODULE_EN.bits.TNC_BCE_EN &&
        tnc_d1.TNC_MODULE_EN.bits.TNC_GTM_EN) {
      for (int32_t ggm_id = 1; ggm_id < GGM_SIZE; ggm_id++) {
        if (tnc_d1.TNC_CURVE_GGM_LUT[ggm_id-1].bits.TNC_CURVE_GGM_LUT >
            tnc_d1.TNC_CURVE_GGM_LUT[ggm_id].bits.TNC_CURVE_GGM_LUT) {
          ret = -1;
        }
      }
      if (tnc_d1.TNC_CURVE_GGM_LUT[GGM_SIZE-1].bits.TNC_CURVE_GGM_LUT >
          tnc_d1.TNC_CURVE_GGM_CTRL.bits.TNC_CURVE_GGM_END_VAR) {
        ret = -1;
      }
      if (tnc_d1.TNC_CURVE_GGM_CTRL.bits.TNC_CURVE_GGM_END_VAR != 1023) {
        ret = -1;
      }
    }
  }
  return ret;
}

int32_t CheckTuningImgsys(const mtk_img_uapi_meta_raw_stats_cfg &meta,
                          const NSIspTuning::EStage_T &stage) {
  int32_t ret = 0;
  if (CheckTuningImgsysBPC(meta) != 0) {
    printf("\t\t\tCheck BPC FAIL\n");
    ret = -1;
  }
  if (CheckTuningImgsysDM(meta) != 0) {
    printf("\t\t\tCheck DM FAIL\n");
    ret = -1;
  }
  if (CheckTuningImgsysDGN(meta) != 0) {
    printf("\t\t\tCheck DGN FAIL\n");
    ret = -1;
  }
  if (CheckTuningImgsysGGM(meta) != 0) {
    printf("\t\t\tCheck GGM FAIL\n");
    ret = -1;
  }
  if (CheckTuningImgsysG2CX(meta) != 0) {
    printf("\t\t\tCheck G2CX FAIL\n");
    ret = -1;
  }
  if (CheckTuningImgsysLTM(meta) != 0) {
    printf("\t\t\tCheck LTM FAIL\n");
    ret = -1;
  }
  if (CheckTuningImgsysTNC(meta) != 0) {
    printf("\t\t\tCheck TNC FAIL\n");
    ret = -1;
  }
  return ret;
}
