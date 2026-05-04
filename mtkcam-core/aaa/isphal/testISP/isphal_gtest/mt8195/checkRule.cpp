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

#include <aaa/isphal/testISP/isphal_gtest/mt8195/checkRule.h>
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

// Check Rules
int32_t CheckEnableCamsys(const mtk_cam_uapi_meta_raw_stats_cfg &meta) {
  int32_t ret = -1;
  if (meta.prot.acts_r1_enable ||
      meta.prot.bpc_r1_enable ||
      meta.prot.bpc_r2_enable ||
      meta.prot.bpc_r3_enable ||
      meta.prot.cac_enable ||
      meta.prot.ccm_r1_enable ||
      meta.prot.ccm_r2_enable ||
      meta.prot.ccm_r3_enable ||
      meta.prot.dm_tuning_enable ||
      meta.prot.drzh2n_r1_tuning_enable ||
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
      meta.prot.drzs8t_r1_tuning_enable ||
      meta.prot.drzs8t_r2_tuning_enable ||
      meta.prot.fus_enable ||
      meta.prot.g2c_r1_enable ||
      meta.prot.g2c_r2_enable ||
      meta.prot.g2c_r3_enable ||
      meta.prot.ggm_r1_tuning_enable ||
      meta.prot.ggm_r2_tuning_enable ||
      meta.prot.ggm_r3_tuning_enable ||
      meta.prot.hlr_enable ||
      meta.prot.lsc_enable ||
      meta.prot.ltms_enable ||
      meta.prot.ltm_enable ||
      meta.prot.obc_r1_enable ||
      meta.prot.obc_r2_enable ||
      meta.prot.obc_r3_enable ||
      meta.prot.tcy_r1_enable ||
      meta.prot.tcy_r2_enable ||
      meta.prot.tncs_r1_enable) {
    ret = 0;
  }
  CHECK_RULE_LOGD("[%s] ret(%d) "
    "acts_r1_enable(%d) "
    "bpc_r1_enable(%d) "
    "bpc_r2_enable(%d) "
    "bpc_r3_enable(%d) "
    "cac_enable(%d) "
    "ccm_r1_enable(%d) "
    "ccm_r2_enable(%d) "
    "ccm_r3_enable(%d) "
    "dm_tuning_enable(%d) "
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
    "drzs8t_r1_tuning_enable(%d) "
    "drzs8t_r2_tuning_enable(%d) "
    "fus_enable(%d) "
    "g2c_r1_enable(%d) "
    "g2c_r2_enable(%d) "
    "g2c_r3_enable(%d) "
    "ggm_r1_tuning_enable(%d) "
    "ggm_r2_tuning_enable(%d) "
    "ggm_r3_tuning_enable(%d) "
    "hlr_enable(%d) "
    "lsc_enable(%d) "
    "ltms_enable(%d) "
    "ltm_enable(%d) "
    "obc_r1_enable(%d) "
    "obc_r2_enable(%d) "
    "obc_r3_enable(%d) "
    "tcy_r1_enable(%d) "
    "tcy_r2_enable(%d) "
    "tncs_r1_enable(%d) ",
    __FUNCTION__, ret,
    meta.prot.acts_r1_enable,
    meta.prot.bpc_r1_enable,
    meta.prot.bpc_r2_enable,
    meta.prot.bpc_r3_enable,
    meta.prot.cac_enable,
    meta.prot.ccm_r1_enable,
    meta.prot.ccm_r2_enable,
    meta.prot.ccm_r3_enable,
    meta.prot.dm_tuning_enable,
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
    meta.prot.drzs8t_r1_tuning_enable,
    meta.prot.drzs8t_r2_tuning_enable,
    meta.prot.fus_enable,
    meta.prot.g2c_r1_enable,
    meta.prot.g2c_r2_enable,
    meta.prot.g2c_r3_enable,
    meta.prot.ggm_r1_tuning_enable,
    meta.prot.ggm_r2_tuning_enable,
    meta.prot.ggm_r3_tuning_enable,
    meta.prot.hlr_enable,
    meta.prot.lsc_enable,
    meta.prot.ltms_enable,
    meta.prot.ltm_enable,
    meta.prot.obc_r1_enable,
    meta.prot.obc_r2_enable,
    meta.prot.obc_r3_enable,
    meta.prot.tcy_r1_enable,
    meta.prot.tcy_r2_enable,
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
      meta.prot.drzh2n_t1_tuning_enable ||
      meta.prot.drzh2n_t2_tuning_enable ||
      meta.prot.drzh2n_t3_tuning_enable ||
      meta.prot.drzh2n_t4_tuning_enable ||
      meta.prot.drzh2n_t5_tuning_enable ||
      meta.prot.drzh2n_t6_tuning_enable ||
      meta.prot.drzh2n_d1_tuning_enable ||
      meta.prot.drzs8t_d1_tuning_enable ||
      meta.prot.ggm_t1_tuning_enable ||
      meta.prot.qrm_t1_tuning_enable ||
      meta.prot.rec_d1_tuning_enable ||
      meta.prot.rzh4n6t_p1a_tuning_enable ||
      meta.prot.rzh4n6t_p1b_tuning_enable ||
      meta.prot.tncs_t1_tuning_enable ||
      meta.prot.traw_tuning_enable ||
      meta.prot.bpc_t1_enable ||
      meta.prot.c2g_t1_enable ||
      meta.prot.cac_t1_enable ||
      meta.prot.ccm_t1_enable ||
      meta.prot.g2cx_t1_enable ||
      meta.prot.hlr_t1_enable ||
      meta.prot.iggm_t1_enable ||
      meta.prot.lsc_t1_enable ||
      meta.prot.ltm_t1_enable ||
      meta.prot.obc_t1_enable ||
      meta.prot.qbpc_t1_enable ||
      meta.prot.tcy_t1_enable ||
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
      meta.prot.tnc_d1_enable ||
      meta.prot.tnr_d1_enable ||
      meta.prot.pq_dip_tuning_enable ||
      meta.prot.tdshp_p1a_enable ||
      meta.prot.tdshp_p1b_enable ||
      meta.prot.me_e1_enable) {
    ret = 0;
  }
  CHECK_RULE_LOGD("[%s] ret(%d) "
    "dm_t1_tuning_enable(%d) "
    "drzh2n_t1_tuning_enable(%d) "
    "drzh2n_t2_tuning_enable(%d) "
    "drzh2n_t3_tuning_enable(%d) "
    "drzh2n_t4_tuning_enable(%d) "
    "drzh2n_t5_tuning_enable(%d) "
    "drzh2n_t6_tuning_enable(%d) "
    "drzh2n_d1_tuning_enable(%d) "
    "drzs8t_d1_tuning_enable(%d) "
    "ggm_t1_tuning_enable(%d) "
    "qrm_t1_tuning_enable(%d) "
    "rec_d1_tuning_enable(%d) "
    "rzh4n6t_p1a_tuning_enable(%d) "
    "rzh4n6t_p1b_tuning_enable(%d) "
    "tncs_t1_tuning_enable(%d) "
    "traw_tuning_enable(%d) "
    "bpc_t1_enable(%d) "
    "c2g_t1_enable(%d) "
    "cac_t1_enable(%d) "
    "ccm_t1_enable(%d) "
    "g2cx_t1_enable(%d) "
    "hlr_t1_enable(%d) "
    "iggm_t1_enable(%d) "
    "lsc_t1_enable(%d) "
    "ltm_t1_enable(%d) "
    "obc_t1_enable(%d) "
    "qbpc_t1_enable(%d) "
    "tcy_t1_enable(%d) "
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
    "tnc_d1_enable(%d) "
    "tnr_d1_enable(%d) "
    "pq_dip_tuning_enable(%d) "
    "tdshp_p1a_enable(%d) "
    "tdshp_p1b_enable(%d) "
    "me_e1_enable(%d) ",
    __FUNCTION__, ret,
    meta.prot.dm_t1_tuning_enable,
    meta.prot.drzh2n_t1_tuning_enable,
    meta.prot.drzh2n_t2_tuning_enable,
    meta.prot.drzh2n_t3_tuning_enable,
    meta.prot.drzh2n_t4_tuning_enable,
    meta.prot.drzh2n_t5_tuning_enable,
    meta.prot.drzh2n_t6_tuning_enable,
    meta.prot.drzh2n_d1_tuning_enable,
    meta.prot.drzs8t_d1_tuning_enable,
    meta.prot.ggm_t1_tuning_enable,
    meta.prot.qrm_t1_tuning_enable,
    meta.prot.rec_d1_tuning_enable,
    meta.prot.rzh4n6t_p1a_tuning_enable,
    meta.prot.rzh4n6t_p1b_tuning_enable,
    meta.prot.tncs_t1_tuning_enable,
    meta.prot.traw_tuning_enable,
    meta.prot.bpc_t1_enable,
    meta.prot.c2g_t1_enable,
    meta.prot.cac_t1_enable,
    meta.prot.ccm_t1_enable,
    meta.prot.g2cx_t1_enable,
    meta.prot.hlr_t1_enable,
    meta.prot.iggm_t1_enable,
    meta.prot.lsc_t1_enable,
    meta.prot.ltm_t1_enable,
    meta.prot.obc_t1_enable,
    meta.prot.qbpc_t1_enable,
    meta.prot.tcy_t1_enable,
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
    meta.prot.tnc_d1_enable,
    meta.prot.tnr_d1_enable,
    meta.prot.pq_dip_tuning_enable,
    meta.prot.tdshp_p1a_enable,
    meta.prot.tdshp_p1b_enable,
    meta.prot.me_e1_enable);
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
  return ret;
}
