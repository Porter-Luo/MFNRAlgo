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

#ifndef AAA_ISPHAL_TESTISP_ISPHAL_GTEST_MT6886_CHECKRULE_REG_H_
#define AAA_ISPHAL_TESTISP_ISPHAL_GTEST_MT6886_CHECKRULE_REG_H_

#include <camsys/mtk_cam_metabuf.h>
#include <imgsys/mtk_img_metabuf.h>

#define CHECK_BOUNDARY(ret, value, min, max) \
  if (value < min || value > max)            \
    ret = -1;

#define CHECK_BOUNDARY_SIGN(ret, bit, value, min, max) \
  {                                                    \
    struct TEMP {                                      \
      int val : bit;                                   \
    };                                                 \
    TEMP temp = {};                                    \
    temp.val = value;                                  \
    CHECK_BOUNDARY(ret, temp.val, min, max)            \
  }

int32_t CheckTuningCamsysCCMReg(const mtk_cam_uapi_meta_raw_stats_cfg& meta) {
  int32_t ret = 0;

  CHECK_BOUNDARY(ret, meta.prot.ccm_r1_param.ccm_acc, 6, 11);
  CHECK_BOUNDARY(ret, meta.prot.ccm_r1_param.ccm_cfc_en, 0, 1);
  CHECK_BOUNDARY(ret, meta.prot.ccm_r2_param.ccm_acc, 6, 11);
  CHECK_BOUNDARY(ret, meta.prot.ccm_r2_param.ccm_cfc_en, 0, 1);
  CHECK_BOUNDARY(ret, meta.prot.ccm_r3_param.ccm_acc, 6, 11);
  CHECK_BOUNDARY(ret, meta.prot.ccm_r3_param.ccm_cfc_en, 0, 1);

  return ret;
}

int32_t CheckTuningCamsysDMReg(const mtk_cam_uapi_meta_raw_stats_cfg& meta) {
  int32_t ret = 0;

  CHECK_BOUNDARY(ret, meta.prot.dm_r1.DM_INTP_CRS.bits.DM_CDG_RAT, 0, 16);
  CHECK_BOUNDARY(ret, meta.prot.dm_r1.DM_NR_STR.bits.DM_N2_STR, 0, 16);
  CHECK_BOUNDARY(ret, meta.prot.dm_r1.DM_NR_STR.bits.DM_N1_STR, 0, 16);
  CHECK_BOUNDARY(ret, meta.prot.dm_r1.DM_NR_STR.bits.DM_N0_STR, 0, 16);
  CHECK_BOUNDARY(ret, meta.prot.dm_r1.DM_NR_STR.bits.DM_XTK_RAT, 0, 16);
  CHECK_BOUNDARY(ret, meta.prot.dm_r1.DM_DSB.bits.DM_SC_RAT, 0, 16);
  CHECK_BOUNDARY(ret, meta.prot.dm_r1.DM_DSB.bits.DM_SL_RAT, 0, 16);
  CHECK_BOUNDARY(ret, meta.prot.dm_r1.DM_EST_CTL.bits.DM_P1_BLD, 0, 16);
  CHECK_BOUNDARY(ret, meta.prot.dm_r1.DM_EE.bits.DM_HPOS_GN, 0, 16);
  CHECK_BOUNDARY(ret, meta.prot.dm_r1.DM_EE.bits.DM_HNEG_GN, 0, 16);
  CHECK_BOUNDARY(ret, meta.prot.dm_r1.DM_LMT.bits.DM_LMT_UPB, 128, 255);
  CHECK_BOUNDARY(ret, meta.prot.dm_r1.DM_LMT.bits.DM_LMT_LWB, 0, 128);
  CHECK_BOUNDARY(ret, meta.prot.dm_r1.DM_RCCC.bits.DM_RCDM_SL, 1, 2048);
  CHECK_BOUNDARY(ret, meta.prot.dm_r1.DM_HFD_1.bits.DM_HFD_CDG_SL, 0, 10);
  CHECK_BOUNDARY(ret, meta.prot.dm_r1.DM_HFD_1.bits.DM_HFD_DGRD_SL, 0, 10);
  CHECK_BOUNDARY(ret, meta.prot.dm_r1.DM_HFD_2.bits.DM_HFD_STR, 0, 8);

  return ret;
}

int32_t CheckTuningCamsysDRZH2NReg(
    const mtk_cam_uapi_meta_raw_stats_cfg& meta) {
  int32_t ret = 0;

  CHECK_BOUNDARY(ret, meta.prot.drzh2n_r1_param.drzh2n_hori_tbl_sel, 0, 5);
  CHECK_BOUNDARY(ret, meta.prot.drzh2n_r1_param.drzh2n_vert_tbl_sel, 0, 5);
  CHECK_BOUNDARY(ret, meta.prot.drzh2n_r2_param.drzh2n_hori_tbl_sel, 0, 5);
  CHECK_BOUNDARY(ret, meta.prot.drzh2n_r2_param.drzh2n_vert_tbl_sel, 0, 5);
  CHECK_BOUNDARY(ret, meta.prot.drzh2n_r3_param.drzh2n_hori_tbl_sel, 0, 5);
  CHECK_BOUNDARY(ret, meta.prot.drzh2n_r3_param.drzh2n_vert_tbl_sel, 0, 5);
  CHECK_BOUNDARY(ret, meta.prot.drzh2n_r4_param.drzh2n_hori_tbl_sel, 0, 5);
  CHECK_BOUNDARY(ret, meta.prot.drzh2n_r4_param.drzh2n_vert_tbl_sel, 0, 5);
  CHECK_BOUNDARY(ret, meta.prot.drzh2n_r5_param.drzh2n_hori_tbl_sel, 0, 5);
  CHECK_BOUNDARY(ret, meta.prot.drzh2n_r5_param.drzh2n_vert_tbl_sel, 0, 5);
  CHECK_BOUNDARY(ret, meta.prot.drzh2n_r6_param.drzh2n_hori_tbl_sel, 0, 5);
  CHECK_BOUNDARY(ret, meta.prot.drzh2n_r6_param.drzh2n_vert_tbl_sel, 0, 5);
  CHECK_BOUNDARY(ret, meta.prot.drzh2n_r7_param.drzh2n_hori_tbl_sel, 0, 5);
  CHECK_BOUNDARY(ret, meta.prot.drzh2n_r7_param.drzh2n_vert_tbl_sel, 0, 5);
  CHECK_BOUNDARY(ret, meta.prot.drzh2n_r8_param.drzh2n_hori_tbl_sel, 0, 5);
  CHECK_BOUNDARY(ret, meta.prot.drzh2n_r8_param.drzh2n_vert_tbl_sel, 0, 5);
  CHECK_BOUNDARY(ret, meta.prot.drzh2n_r11_param.drzh2n_hori_tbl_sel, 0, 5);
  CHECK_BOUNDARY(ret, meta.prot.drzh2n_r11_param.drzh2n_vert_tbl_sel, 0, 5);
  CHECK_BOUNDARY(ret, meta.prot.drzh2n_r12_param.drzh2n_hori_tbl_sel, 0, 5);
  CHECK_BOUNDARY(ret, meta.prot.drzh2n_r12_param.drzh2n_vert_tbl_sel, 0, 5);

  return ret;
}

int32_t CheckTuningCamsysDRZS4NReg(
    const mtk_cam_uapi_meta_raw_stats_cfg& meta) {
  int32_t ret = 0;

  CHECK_BOUNDARY(ret, meta.prot.drzs4n_r1_param.drzs4n_hori_tbl_sel, 0, 6);
  CHECK_BOUNDARY(ret, meta.prot.drzs4n_r1_param.drzs4n_vert_tbl_sel, 0, 6);
  CHECK_BOUNDARY(ret, meta.prot.drzs4n_r3_param.drzs4n_hori_tbl_sel, 0, 6);
  CHECK_BOUNDARY(ret, meta.prot.drzs4n_r3_param.drzs4n_vert_tbl_sel, 0, 6);

  return ret;
}

int32_t CheckTuningCamsysLSCReg(const mtk_cam_uapi_meta_raw_stats_cfg& meta) {
  int32_t ret = 0;

  // CHECK_BOUNDARY(ret, meta.prot.lsc_param.lsc_sdblk_min_gain1x_en, 0, 1);

  return ret;
}

int32_t CheckTuningCamsysLTMSReg(const mtk_cam_uapi_meta_raw_stats_cfg& meta) {
  int32_t ret = 0;

  CHECK_BOUNDARY(ret, meta.prot.ltms_param.ltms_gamma_en, 0, 1);
  CHECK_BOUNDARY(
      ret,
      meta.prot.ltms_r1.LTMS_MAX_DIV.bits.LTMS_CLIP_TH_ALPHA_BASE_SHIFT_BIT, 0,
      28);
  CHECK_BOUNDARY(ret, meta.prot.ltms_r1.LTMS_BLKHIST_INT.bits.LTMS_BLKHIST_INT1,
                 1, 16383);
  CHECK_BOUNDARY(ret, meta.prot.ltms_r1.LTMS_BLKHIST_INT.bits.LTMS_BLKHIST_INT2,
                 1, 16383);
  CHECK_BOUNDARY(ret, meta.prot.ltms_r1.LTMS_CLIP_TH_CAL.bits.LTMS_CLP_HLTHD, 0,
                 1024);
  CHECK_BOUNDARY(ret, meta.prot.ltms_r1.LTMS_GLBHIST_INT.bits.LTMS_GLBHIST_INT,
                 1, 32767);

  return ret;
}

int32_t CheckTuningCamsysRNRReg(const mtk_cam_uapi_meta_raw_stats_cfg& meta) {
  int32_t ret = 0;

  // CHECK_BOUNDARY(ret, meta.prot.rnr_r1_param.rnr_slk_gain_0, 0, 255);
  // CHECK_BOUNDARY(ret, meta.prot.rnr_r1_param.rnr_slk_gain_1, 0, 255);
  // CHECK_BOUNDARY(ret, meta.prot.rnr_r2_param.rnr_slk_gain_0, 0, 255);
  // CHECK_BOUNDARY(ret, meta.prot.rnr_r2_param.rnr_slk_gain_1, 0, 255);
  // CHECK_BOUNDARY(ret, meta.prot.rnr_r3_param.rnr_slk_gain_0, 0, 255);
  // CHECK_BOUNDARY(ret, meta.prot.rnr_r3_param.rnr_slk_gain_1, 0, 255);

  return ret;
}

int32_t CheckTuningCamsysBPCReg(const mtk_cam_uapi_meta_raw_stats_cfg& meta) {
  int32_t ret = 0;

  CHECK_BOUNDARY(ret, meta.prot.bpc_r1.BPC_BPC_BLD_2.bits.BPC_BPC_SEMI_RATIO, 0,
                 64);
  CHECK_BOUNDARY(ret, meta.prot.bpc_r1.BPC_BPC_BLD_2.bits.BPC_BPC_BLD0, 0, 64);
  CHECK_BOUNDARY(ret, meta.prot.bpc_r1.BPC_BPC_BLD_2.bits.BPC_BPC_BLD1, 0, 64);
  CHECK_BOUNDARY(ret, meta.prot.bpc_r1.BPC_PDC_CON.bits.BPC_PDC_MODE, 0, 2);
  CHECK_BOUNDARY(
      ret, meta.prot.bpc_r1.BPC_PDC_DIFF_TH_GR_SLP.bits.BPC_PDC_DIFF_TH_GR_SLP3,
      0, 64);
  CHECK_BOUNDARY(
      ret, meta.prot.bpc_r1.BPC_PDC_DIFF_TH_GR_SLP.bits.BPC_PDC_DIFF_TH_GR_SLP2,
      0, 64);
  CHECK_BOUNDARY(
      ret, meta.prot.bpc_r1.BPC_PDC_DIFF_TH_GR_SLP.bits.BPC_PDC_DIFF_TH_GR_SLP1,
      0, 64);
  CHECK_BOUNDARY(
      ret, meta.prot.bpc_r1.BPC_PDC_DIFF_TH_GB_SLP.bits.BPC_PDC_DIFF_TH_GB_SLP3,
      0, 64);
  CHECK_BOUNDARY(
      ret, meta.prot.bpc_r1.BPC_PDC_DIFF_TH_GB_SLP.bits.BPC_PDC_DIFF_TH_GB_SLP2,
      0, 64);
  CHECK_BOUNDARY(
      ret, meta.prot.bpc_r1.BPC_PDC_DIFF_TH_GB_SLP.bits.BPC_PDC_DIFF_TH_GB_SLP1,
      0, 64);
  CHECK_BOUNDARY(
      ret, meta.prot.bpc_r1.BPC_PDC_DIFF_TH_R_SLP.bits.BPC_PDC_DIFF_TH_R_SLP3,
      0, 64);
  CHECK_BOUNDARY(
      ret, meta.prot.bpc_r1.BPC_PDC_DIFF_TH_R_SLP.bits.BPC_PDC_DIFF_TH_R_SLP2,
      0, 64);
  CHECK_BOUNDARY(
      ret, meta.prot.bpc_r1.BPC_PDC_DIFF_TH_R_SLP.bits.BPC_PDC_DIFF_TH_R_SLP1,
      0, 64);
  CHECK_BOUNDARY(
      ret, meta.prot.bpc_r1.BPC_PDC_DIFF_TH_B_SLP.bits.BPC_PDC_DIFF_TH_B_SLP3,
      0, 64);
  CHECK_BOUNDARY(
      ret, meta.prot.bpc_r1.BPC_PDC_DIFF_TH_B_SLP.bits.BPC_PDC_DIFF_TH_B_SLP2,
      0, 64);
  CHECK_BOUNDARY(
      ret, meta.prot.bpc_r1.BPC_PDC_DIFF_TH_B_SLP.bits.BPC_PDC_DIFF_TH_B_SLP1,
      0, 64);
  CHECK_BOUNDARY_SIGN(
      ret, 13, meta.prot.bpc_r1.BPC_BPC_OBC_ZOFST.bits.BPC_OBC_ZOFST, -4095, 0);
  CHECK_BOUNDARY(ret, meta.prot.bpc_r2.BPC_BPC_BLD_2.bits.BPC_BPC_SEMI_RATIO, 0,
                 64);
  CHECK_BOUNDARY(ret, meta.prot.bpc_r2.BPC_BPC_BLD_2.bits.BPC_BPC_BLD0, 0, 64);
  CHECK_BOUNDARY(ret, meta.prot.bpc_r2.BPC_BPC_BLD_2.bits.BPC_BPC_BLD1, 0, 64);
  CHECK_BOUNDARY(ret, meta.prot.bpc_r2.BPC_PDC_CON.bits.BPC_PDC_MODE, 0, 2);
  CHECK_BOUNDARY(
      ret, meta.prot.bpc_r2.BPC_PDC_DIFF_TH_GR_SLP.bits.BPC_PDC_DIFF_TH_GR_SLP3,
      0, 64);
  CHECK_BOUNDARY(
      ret, meta.prot.bpc_r2.BPC_PDC_DIFF_TH_GR_SLP.bits.BPC_PDC_DIFF_TH_GR_SLP2,
      0, 64);
  CHECK_BOUNDARY(
      ret, meta.prot.bpc_r2.BPC_PDC_DIFF_TH_GR_SLP.bits.BPC_PDC_DIFF_TH_GR_SLP1,
      0, 64);
  CHECK_BOUNDARY(
      ret, meta.prot.bpc_r2.BPC_PDC_DIFF_TH_GB_SLP.bits.BPC_PDC_DIFF_TH_GB_SLP3,
      0, 64);
  CHECK_BOUNDARY(
      ret, meta.prot.bpc_r2.BPC_PDC_DIFF_TH_GB_SLP.bits.BPC_PDC_DIFF_TH_GB_SLP2,
      0, 64);
  CHECK_BOUNDARY(
      ret, meta.prot.bpc_r2.BPC_PDC_DIFF_TH_GB_SLP.bits.BPC_PDC_DIFF_TH_GB_SLP1,
      0, 64);
  CHECK_BOUNDARY(
      ret, meta.prot.bpc_r2.BPC_PDC_DIFF_TH_R_SLP.bits.BPC_PDC_DIFF_TH_R_SLP3,
      0, 64);
  CHECK_BOUNDARY(
      ret, meta.prot.bpc_r2.BPC_PDC_DIFF_TH_R_SLP.bits.BPC_PDC_DIFF_TH_R_SLP2,
      0, 64);
  CHECK_BOUNDARY(
      ret, meta.prot.bpc_r2.BPC_PDC_DIFF_TH_R_SLP.bits.BPC_PDC_DIFF_TH_R_SLP1,
      0, 64);
  CHECK_BOUNDARY(
      ret, meta.prot.bpc_r2.BPC_PDC_DIFF_TH_B_SLP.bits.BPC_PDC_DIFF_TH_B_SLP3,
      0, 64);
  CHECK_BOUNDARY(
      ret, meta.prot.bpc_r2.BPC_PDC_DIFF_TH_B_SLP.bits.BPC_PDC_DIFF_TH_B_SLP2,
      0, 64);
  CHECK_BOUNDARY(
      ret, meta.prot.bpc_r2.BPC_PDC_DIFF_TH_B_SLP.bits.BPC_PDC_DIFF_TH_B_SLP1,
      0, 64);
  CHECK_BOUNDARY_SIGN(
      ret, 13, meta.prot.bpc_r2.BPC_BPC_OBC_ZOFST.bits.BPC_OBC_ZOFST, -4095, 0);
  CHECK_BOUNDARY(ret, meta.prot.bpc_r3.BPC_BPC_BLD_2.bits.BPC_BPC_SEMI_RATIO, 0,
                 64);
  CHECK_BOUNDARY(ret, meta.prot.bpc_r3.BPC_BPC_BLD_2.bits.BPC_BPC_BLD0, 0, 64);
  CHECK_BOUNDARY(ret, meta.prot.bpc_r3.BPC_BPC_BLD_2.bits.BPC_BPC_BLD1, 0, 64);
  CHECK_BOUNDARY(ret, meta.prot.bpc_r3.BPC_PDC_CON.bits.BPC_PDC_MODE, 0, 2);
  CHECK_BOUNDARY(
      ret, meta.prot.bpc_r3.BPC_PDC_DIFF_TH_GR_SLP.bits.BPC_PDC_DIFF_TH_GR_SLP3,
      0, 64);
  CHECK_BOUNDARY(
      ret, meta.prot.bpc_r3.BPC_PDC_DIFF_TH_GR_SLP.bits.BPC_PDC_DIFF_TH_GR_SLP2,
      0, 64);
  CHECK_BOUNDARY(
      ret, meta.prot.bpc_r3.BPC_PDC_DIFF_TH_GR_SLP.bits.BPC_PDC_DIFF_TH_GR_SLP1,
      0, 64);
  CHECK_BOUNDARY(
      ret, meta.prot.bpc_r3.BPC_PDC_DIFF_TH_GB_SLP.bits.BPC_PDC_DIFF_TH_GB_SLP3,
      0, 64);
  CHECK_BOUNDARY(
      ret, meta.prot.bpc_r3.BPC_PDC_DIFF_TH_GB_SLP.bits.BPC_PDC_DIFF_TH_GB_SLP2,
      0, 64);
  CHECK_BOUNDARY(
      ret, meta.prot.bpc_r3.BPC_PDC_DIFF_TH_GB_SLP.bits.BPC_PDC_DIFF_TH_GB_SLP1,
      0, 64);
  CHECK_BOUNDARY(
      ret, meta.prot.bpc_r3.BPC_PDC_DIFF_TH_R_SLP.bits.BPC_PDC_DIFF_TH_R_SLP3,
      0, 64);
  CHECK_BOUNDARY(
      ret, meta.prot.bpc_r3.BPC_PDC_DIFF_TH_R_SLP.bits.BPC_PDC_DIFF_TH_R_SLP2,
      0, 64);
  CHECK_BOUNDARY(
      ret, meta.prot.bpc_r3.BPC_PDC_DIFF_TH_R_SLP.bits.BPC_PDC_DIFF_TH_R_SLP1,
      0, 64);
  CHECK_BOUNDARY(
      ret, meta.prot.bpc_r3.BPC_PDC_DIFF_TH_B_SLP.bits.BPC_PDC_DIFF_TH_B_SLP3,
      0, 64);
  CHECK_BOUNDARY(
      ret, meta.prot.bpc_r3.BPC_PDC_DIFF_TH_B_SLP.bits.BPC_PDC_DIFF_TH_B_SLP2,
      0, 64);
  CHECK_BOUNDARY(
      ret, meta.prot.bpc_r3.BPC_PDC_DIFF_TH_B_SLP.bits.BPC_PDC_DIFF_TH_B_SLP1,
      0, 64);
  CHECK_BOUNDARY_SIGN(
      ret, 13, meta.prot.bpc_r3.BPC_BPC_OBC_ZOFST.bits.BPC_OBC_ZOFST, -4095, 0);

  return ret;
}

int32_t CheckTuningCamsysFUSReg(const mtk_cam_uapi_meta_raw_stats_cfg& meta) {
  int32_t ret = 0;

  CHECK_BOUNDARY(ret, meta.prot.fus_r1.FUS_RATIO_01.bits.FUS_HDR_RATIO_01, 1,
                 131072);
  CHECK_BOUNDARY(ret, meta.prot.fus_r1.FUS_RATIO_02.bits.FUS_HDR_RATIO_02, 1,
                 131072);
  CHECK_BOUNDARY(ret, meta.prot.fus_r1.FUS_RATIO_12.bits.FUS_HDR_RATIO_12, 1,
                 32768);
  CHECK_BOUNDARY(ret, meta.prot.fus_r1.FUS_TUNE_OS2.bits.FUS_OSC_COUNT, 0, 16);
  CHECK_BOUNDARY(ret, meta.prot.fus_r1.FUS_TUNE_OS2.bits.FUS_OSC_BLDWD_0, 0,
                 12);
  CHECK_BOUNDARY(ret, meta.prot.fus_r1.FUS_TUNE_OS2.bits.FUS_OSC_BLDWD_1, 0,
                 12);
  CHECK_BOUNDARY(ret, meta.prot.fus_r1.FUS_TUNE_OS2.bits.FUS_OSC_BLDWD_2, 0,
                 12);
  CHECK_BOUNDARY(ret, meta.prot.fus_r1.FUS_TUNE_MO.bits.FUS_MO_TH, 0, 8);
  CHECK_BOUNDARY(ret, meta.prot.fus_r1.FUS_TUNE_MO.bits.FUS_MO_BLDWD, 0, 12);
  CHECK_BOUNDARY(ret, meta.prot.fus_r1.FUS_TUNE_MO.bits.FUS_MOSE_RATIO_0, 0, 8);
  CHECK_BOUNDARY(ret, meta.prot.fus_r1.FUS_TUNE_MO.bits.FUS_MOSE_RATIO_1, 0, 8);
  CHECK_BOUNDARY(ret, meta.prot.fus_r1.FUS_NR_TUNE_0.bits.FUS_NR_E0_RAT, 0,
                 512);
  CHECK_BOUNDARY(ret, meta.prot.fus_r1.FUS_NR_TUNE_0.bits.FUS_NR_E0_PRE_RAT, 0,
                 16);
  CHECK_BOUNDARY(ret, meta.prot.fus_r1.FUS_NR_TUNE_1.bits.FUS_NR_E1_RAT, 0,
                 512);
  CHECK_BOUNDARY(ret, meta.prot.fus_r1.FUS_NR_TUNE_1.bits.FUS_NR_E1_PRE_RAT, 0,
                 16);
  CHECK_BOUNDARY(ret, meta.prot.fus_r1.FUS_NR_TUNE_2.bits.FUS_NR_E2_RAT, 0,
                 512);
  CHECK_BOUNDARY(ret, meta.prot.fus_r1.FUS_NR_TUNE_2.bits.FUS_NR_E2_PRE_RAT, 0,
                 16);
  CHECK_BOUNDARY(ret, meta.prot.fus_r1.FUS_NR_ANC_0.bits.FUS_NR_E0_NM_BLDWD, 0,
                 16);
  CHECK_BOUNDARY(ret, meta.prot.fus_r1.FUS_NR_ANC_1.bits.FUS_NR_E1_NM_BLDWD, 0,
                 16);
  CHECK_BOUNDARY(ret, meta.prot.fus_r1.FUS_NR_ANC_2.bits.FUS_NR_E2_NM_BLDWD, 0,
                 16);
  CHECK_BOUNDARY(ret, meta.prot.fus_r1.FUS_CONFIG.bits.FUS_MO_FUNC, 0, 2);

  return ret;
}

int32_t CheckTuningCamsysG2CReg(const mtk_cam_uapi_meta_raw_stats_cfg& meta) {
  int32_t ret = 0;

  CHECK_BOUNDARY_SIGN(ret, 15, meta.prot.g2c_r1.G2C_CONV_0B.bits.G2C_Y_OFST,
                      -1024, 1023);
  CHECK_BOUNDARY_SIGN(ret, 14, meta.prot.g2c_r1.G2C_CONV_1B.bits.G2C_U_OFST,
                      -512, 511);
  CHECK_BOUNDARY_SIGN(ret, 14, meta.prot.g2c_r1.G2C_CONV_2B.bits.G2C_V_OFST,
                      -512, 511);
  CHECK_BOUNDARY_SIGN(ret, 15, meta.prot.g2c_r2.G2C_CONV_0B.bits.G2C_Y_OFST,
                      -1024, 1023);
  CHECK_BOUNDARY_SIGN(ret, 14, meta.prot.g2c_r2.G2C_CONV_1B.bits.G2C_U_OFST,
                      -512, 511);
  CHECK_BOUNDARY_SIGN(ret, 14, meta.prot.g2c_r2.G2C_CONV_2B.bits.G2C_V_OFST,
                      -512, 511);
  CHECK_BOUNDARY_SIGN(ret, 15, meta.prot.g2c_r3.G2C_CONV_0B.bits.G2C_Y_OFST,
                      -1024, 1023);
  CHECK_BOUNDARY_SIGN(ret, 14, meta.prot.g2c_r3.G2C_CONV_1B.bits.G2C_U_OFST,
                      -512, 511);
  CHECK_BOUNDARY_SIGN(ret, 14, meta.prot.g2c_r3.G2C_CONV_2B.bits.G2C_V_OFST,
                      -512, 511);

  return ret;
}

int32_t CheckTuningCamsysHLRReg(const mtk_cam_uapi_meta_raw_stats_cfg& meta) {
  int32_t ret = 0;

  CHECK_BOUNDARY(ret, meta.prot.hlr_r1.HLR_EST_Y0.bits.HLR_SAT_0, 0, 4096);
  CHECK_BOUNDARY(ret, meta.prot.hlr_r1.HLR_EST_Y0.bits.HLR_SAT_1, 0, 4096);
  CHECK_BOUNDARY(ret, meta.prot.hlr_r1.HLR_EST_Y1.bits.HLR_SAT_2, 0, 4096);
  CHECK_BOUNDARY(ret, meta.prot.hlr_r1.HLR_EST_Y1.bits.HLR_SAT_3, 0, 4096);
  CHECK_BOUNDARY(ret, meta.prot.hlr_r1.HLR_EST_Y2.bits.HLR_SAT_4, 0, 4096);
  CHECK_BOUNDARY(ret, meta.prot.hlr_r1.HLR_EST_Y2.bits.HLR_SAT_5, 0, 4096);
  CHECK_BOUNDARY(ret, meta.prot.hlr_r1.HLR_EST_Y3.bits.HLR_SAT_6, 0, 4096);
  CHECK_BOUNDARY(ret, meta.prot.hlr_r1.HLR_EST_Y3.bits.HLR_SAT_7, 0, 4096);
  CHECK_BOUNDARY(ret, meta.prot.hlr_r1.HLR_EST_X0.bits.HLR_NODE_0, 0, 0);
  CHECK_BOUNDARY(ret, meta.prot.hlr_r1.HLR_EST_X0.bits.HLR_NODE_1, 0, 4096);
  CHECK_BOUNDARY(ret, meta.prot.hlr_r1.HLR_EST_X1.bits.HLR_NODE_2, 0, 4096);
  CHECK_BOUNDARY(ret, meta.prot.hlr_r1.HLR_EST_X1.bits.HLR_NODE_3, 0, 4096);
  CHECK_BOUNDARY(ret, meta.prot.hlr_r1.HLR_EST_X2.bits.HLR_NODE_4, 0, 4096);
  CHECK_BOUNDARY(ret, meta.prot.hlr_r1.HLR_EST_X2.bits.HLR_NODE_5, 0, 4096);
  CHECK_BOUNDARY(ret, meta.prot.hlr_r1.HLR_EST_X3.bits.HLR_NODE_6, 0, 4096);
  CHECK_BOUNDARY(ret, meta.prot.hlr_r1.HLR_EST_X3.bits.HLR_NODE_7, 0, 4096);
  CHECK_BOUNDARY(ret, meta.prot.hlr_r1.HLR_LMG.bits.HLR_BLD_FG, 0, 32);
  CHECK_BOUNDARY(ret, meta.prot.hlr_r1.HLR_EST_DYN.bits.HLR_RED_PRT_STR, 0, 16);
  CHECK_BOUNDARY(ret, meta.prot.hlr_r1.HLR_EST_DYN.bits.HLR_BLUE_PRT_STR, 0,
                 16);
  CHECK_BOUNDARY(ret, meta.prot.hlr_r1.HLR_EST_DYN.bits.HLR_MAX_RAT, 0, 4);
  CHECK_BOUNDARY(ret, meta.prot.hlr_r1.HLR_LINK.bits.HLR_LKSHFT, 0, 20);

  return ret;
}

int32_t CheckTuningCamsysLTMReg(const mtk_cam_uapi_meta_raw_stats_cfg& meta) {
  int32_t ret = 0;

  CHECK_BOUNDARY(ret, meta.prot.ltm_r1.LTM_BLK_NUM.bits.LTM_BLK_X_NUM, 1, 12);
  CHECK_BOUNDARY(ret, meta.prot.ltm_r1.LTM_BLK_NUM.bits.LTM_BLK_Y_NUM, 1, 9);
  CHECK_BOUNDARY(
      ret, meta.prot.ltm_r1.LTM_MAX_DIV.bits.LTM_CLIP_TH_ALPHA_BASE_SHIFT_BIT,
      0, 28);
  CHECK_BOUNDARY(ret, meta.prot.ltm_r1.LTM_CLIP_TH.bits.LTM_CLIP_TH, 4095,
                 4194303);
  CHECK_BOUNDARY(ret, meta.prot.ltm_r1.LTM_CLIP_TH.bits.LTM_WGT_BSH, 0, 12);
  CHECK_BOUNDARY(ret, meta.prot.ltm_r1.LTM_GAIN_MAP.bits.LTM_NONTRAN_MAP_TYPE,
                 0, 8);
  CHECK_BOUNDARY(ret, meta.prot.ltm_r1.LTM_GAIN_MAP.bits.LTM_TRAN_MAP_TYPE, 0,
                 8);
  CHECK_BOUNDARY(ret, meta.prot.ltm_r1.LTM_GAIN_MAP.bits.LTM_TRAN_WGT_TYPE, 0,
                 2);
  CHECK_BOUNDARY(ret, meta.prot.ltm_r1.LTM_GAIN_MAP.bits.LTM_TRAN_WGT, 0, 16);
  CHECK_BOUNDARY(ret, meta.prot.ltm_r1.LTM_OUT_STR.bits.LTM_OUT_STR, 0, 16);

  return ret;
}

int32_t CheckTuningCamsysOBCReg(const mtk_cam_uapi_meta_raw_stats_cfg& meta) {
  int32_t ret = 0;

  CHECK_BOUNDARY(ret, meta.prot.obc_r1.OBC_DBS.bits.OBC_DBS_RATIO, 0, 16);
  CHECK_BOUNDARY_SIGN(ret, 22, meta.prot.obc_r1.OBC_OFFSET_R.bits.OBC_OFST_R,
                      -2097151, 0);
  CHECK_BOUNDARY_SIGN(ret, 22, meta.prot.obc_r1.OBC_OFFSET_GR.bits.OBC_OFST_GR,
                      -2097151, 0);
  CHECK_BOUNDARY_SIGN(ret, 22, meta.prot.obc_r1.OBC_OFFSET_GB.bits.OBC_OFST_GB,
                      -2097151, 0);
  CHECK_BOUNDARY_SIGN(ret, 22, meta.prot.obc_r1.OBC_OFFSET_B.bits.OBC_OFST_B,
                      -2097151, 0);
  CHECK_BOUNDARY(ret, meta.prot.obc_r1.OBC_FRAC_OFST_RB.bits.OBC_OFST_SH_R, 0,
                 10);
  CHECK_BOUNDARY(ret, meta.prot.obc_r1.OBC_FRAC_OFST_RB.bits.OBC_OFST_FRA_R, 0,
                 1023);
  CHECK_BOUNDARY(ret, meta.prot.obc_r1.OBC_FRAC_OFST_RB.bits.OBC_OFST_SH_B, 0,
                 10);
  CHECK_BOUNDARY(ret, meta.prot.obc_r1.OBC_FRAC_OFST_RB.bits.OBC_OFST_FRA_B, 0,
                 1023);
  CHECK_BOUNDARY(ret, meta.prot.obc_r1.OBC_FRAC_OFST_G.bits.OBC_OFST_SH_GR, 0,
                 10);
  CHECK_BOUNDARY(ret, meta.prot.obc_r1.OBC_FRAC_OFST_G.bits.OBC_OFST_FRA_GR, 0,
                 1023);
  CHECK_BOUNDARY(ret, meta.prot.obc_r1.OBC_FRAC_OFST_G.bits.OBC_OFST_SH_GB, 0,
                 10);
  CHECK_BOUNDARY(ret, meta.prot.obc_r1.OBC_FRAC_OFST_G.bits.OBC_OFST_FRA_GB, 0,
                 1023);
  CHECK_BOUNDARY(ret, meta.prot.obc_r1.OBC_GRAY_BLD_0.bits.OBC_NORM_BIT, 10,
                 24);
  CHECK_BOUNDARY(ret, meta.prot.obc_r1.OBC_GRAY_BLD_0.bits.OBC_BLD_MXRT, 0,
                 256);
  CHECK_BOUNDARY(ret, meta.prot.obc_r1.OBC_GRAY_BLD_1.bits.OBC_BLD_SLP, 0,
                 4080);
  CHECK_BOUNDARY(ret, meta.prot.obc_r2.OBC_DBS.bits.OBC_DBS_RATIO, 0, 16);
  CHECK_BOUNDARY_SIGN(ret, 22, meta.prot.obc_r2.OBC_OFFSET_R.bits.OBC_OFST_R,
                      -2097151, 0);
  CHECK_BOUNDARY_SIGN(ret, 22, meta.prot.obc_r2.OBC_OFFSET_GR.bits.OBC_OFST_GR,
                      -2097151, 0);
  CHECK_BOUNDARY_SIGN(ret, 22, meta.prot.obc_r2.OBC_OFFSET_GB.bits.OBC_OFST_GB,
                      -2097151, 0);
  CHECK_BOUNDARY_SIGN(ret, 22, meta.prot.obc_r2.OBC_OFFSET_B.bits.OBC_OFST_B,
                      -2097151, 0);
  CHECK_BOUNDARY(ret, meta.prot.obc_r2.OBC_FRAC_OFST_RB.bits.OBC_OFST_SH_R, 0,
                 10);
  CHECK_BOUNDARY(ret, meta.prot.obc_r2.OBC_FRAC_OFST_RB.bits.OBC_OFST_FRA_R, 0,
                 1023);
  CHECK_BOUNDARY(ret, meta.prot.obc_r2.OBC_FRAC_OFST_RB.bits.OBC_OFST_SH_B, 0,
                 10);
  CHECK_BOUNDARY(ret, meta.prot.obc_r2.OBC_FRAC_OFST_RB.bits.OBC_OFST_FRA_B, 0,
                 1023);
  CHECK_BOUNDARY(ret, meta.prot.obc_r2.OBC_FRAC_OFST_G.bits.OBC_OFST_SH_GR, 0,
                 10);
  CHECK_BOUNDARY(ret, meta.prot.obc_r2.OBC_FRAC_OFST_G.bits.OBC_OFST_FRA_GR, 0,
                 1023);
  CHECK_BOUNDARY(ret, meta.prot.obc_r2.OBC_FRAC_OFST_G.bits.OBC_OFST_SH_GB, 0,
                 10);
  CHECK_BOUNDARY(ret, meta.prot.obc_r2.OBC_FRAC_OFST_G.bits.OBC_OFST_FRA_GB, 0,
                 1023);
  CHECK_BOUNDARY(ret, meta.prot.obc_r2.OBC_GRAY_BLD_0.bits.OBC_NORM_BIT, 10,
                 24);
  CHECK_BOUNDARY(ret, meta.prot.obc_r2.OBC_GRAY_BLD_0.bits.OBC_BLD_MXRT, 0,
                 256);
  CHECK_BOUNDARY(ret, meta.prot.obc_r2.OBC_GRAY_BLD_1.bits.OBC_BLD_SLP, 0,
                 4080);
  CHECK_BOUNDARY(ret, meta.prot.obc_r3.OBC_DBS.bits.OBC_DBS_RATIO, 0, 16);
  CHECK_BOUNDARY_SIGN(ret, 22, meta.prot.obc_r3.OBC_OFFSET_R.bits.OBC_OFST_R,
                      -2097151, 0);
  CHECK_BOUNDARY_SIGN(ret, 22, meta.prot.obc_r3.OBC_OFFSET_GR.bits.OBC_OFST_GR,
                      -2097151, 0);
  CHECK_BOUNDARY_SIGN(ret, 22, meta.prot.obc_r3.OBC_OFFSET_GB.bits.OBC_OFST_GB,
                      -2097151, 0);
  CHECK_BOUNDARY_SIGN(ret, 22, meta.prot.obc_r3.OBC_OFFSET_B.bits.OBC_OFST_B,
                      -2097151, 0);
  CHECK_BOUNDARY(ret, meta.prot.obc_r3.OBC_FRAC_OFST_RB.bits.OBC_OFST_SH_R, 0,
                 10);
  CHECK_BOUNDARY(ret, meta.prot.obc_r3.OBC_FRAC_OFST_RB.bits.OBC_OFST_FRA_R, 0,
                 1023);
  CHECK_BOUNDARY(ret, meta.prot.obc_r3.OBC_FRAC_OFST_RB.bits.OBC_OFST_SH_B, 0,
                 10);
  CHECK_BOUNDARY(ret, meta.prot.obc_r3.OBC_FRAC_OFST_RB.bits.OBC_OFST_FRA_B, 0,
                 1023);
  CHECK_BOUNDARY(ret, meta.prot.obc_r3.OBC_FRAC_OFST_G.bits.OBC_OFST_SH_GR, 0,
                 10);
  CHECK_BOUNDARY(ret, meta.prot.obc_r3.OBC_FRAC_OFST_G.bits.OBC_OFST_FRA_GR, 0,
                 1023);
  CHECK_BOUNDARY(ret, meta.prot.obc_r3.OBC_FRAC_OFST_G.bits.OBC_OFST_SH_GB, 0,
                 10);
  CHECK_BOUNDARY(ret, meta.prot.obc_r3.OBC_FRAC_OFST_G.bits.OBC_OFST_FRA_GB, 0,
                 1023);
  CHECK_BOUNDARY(ret, meta.prot.obc_r3.OBC_GRAY_BLD_0.bits.OBC_NORM_BIT, 10,
                 24);
  CHECK_BOUNDARY(ret, meta.prot.obc_r3.OBC_GRAY_BLD_0.bits.OBC_BLD_MXRT, 0,
                 256);
  CHECK_BOUNDARY(ret, meta.prot.obc_r3.OBC_GRAY_BLD_1.bits.OBC_BLD_SLP, 0,
                 4080);

  return ret;
}

int32_t CheckTuningCamsysQBPCReg(const mtk_cam_uapi_meta_raw_stats_cfg& meta) {
  int32_t ret = 0;

  CHECK_BOUNDARY(ret, meta.prot.qbpc_r1.QBPC_BPD_R1_CTL_5.bits.QBPC_R1_DS2, 0,
                 4);
  CHECK_BOUNDARY(ret, meta.prot.qbpc_r1.QBPC_BPD_R1_CTL_5.bits.QBPC_R1_DS1, 0,
                 10);
  CHECK_BOUNDARY(ret, meta.prot.qbpc_r1.QBPC_BPD_R2_CTL_5.bits.QBPC_R2_DS1, 0,
                 10);
  CHECK_BOUNDARY(ret, meta.prot.qbpc_r1.QBPC_BPD_R3_CTL_5.bits.QBPC_R3_DS1, 0,
                 6);
  CHECK_BOUNDARY(ret, meta.prot.qbpc_r1.QBPC_BPD_R4_CTL_5.bits.QBPC_R4_DS1, 0,
                 4);
  CHECK_BOUNDARY(ret, meta.prot.qbpc_r1.QBPC_BPD_R5_CTL_1.bits.QBPC_R5_THD_GN2,
                 0, 32);
  CHECK_BOUNDARY(ret, meta.prot.qbpc_r1.QBPC_BPD_R5_CTL_1.bits.QBPC_R5_THD_GN1,
                 0, 32);

  return ret;
}

int32_t CheckTuningCamsysQRMReg(const mtk_cam_uapi_meta_raw_stats_cfg& meta) {
  int32_t ret = 0;

  CHECK_BOUNDARY(ret, meta.prot.qrm_r1.QRM_GPE_CTL1.bits.QRM_HV_CDG_RAT, 0, 32);
  CHECK_BOUNDARY(ret, meta.prot.qrm_r1.QRM_GPE_CTL2.bits.QRM_DA_CDG_RAT, 0, 32);
  CHECK_BOUNDARY_SIGN(ret, 12, meta.prot.qrm_r1.QRM_OBC1.bits.QRM_OBC_OFST_B,
                      -2047, 0);
  CHECK_BOUNDARY_SIGN(ret, 12, meta.prot.qrm_r1.QRM_OBC1.bits.QRM_OBC_OFST_R,
                      -2047, 0);
  CHECK_BOUNDARY_SIGN(ret, 12, meta.prot.qrm_r1.QRM_OBC2.bits.QRM_OBC_OFST_GB,
                      -2047, 0);
  CHECK_BOUNDARY_SIGN(ret, 12, meta.prot.qrm_r1.QRM_OBC2.bits.QRM_OBC_OFST_GR,
                      -2047, 0);
  CHECK_BOUNDARY(ret, meta.prot.qrm_r1.QRM_WBG1.bits.QRM_WB_GN_B, 128, 2047);
  CHECK_BOUNDARY(ret, meta.prot.qrm_r1.QRM_WBG1.bits.QRM_WB_GN_R, 128, 2047);
  CHECK_BOUNDARY(ret, meta.prot.qrm_r1.QRM_WBG2.bits.QRM_WB_GN_GB, 128, 2047);
  CHECK_BOUNDARY(ret, meta.prot.qrm_r1.QRM_WBG2.bits.QRM_WB_GN_GR, 128, 2047);
  CHECK_BOUNDARY(ret, meta.prot.qrm_r1.QRM_WBG3.bits.QRM_WB_IGN_B, 128, 2047);
  CHECK_BOUNDARY(ret, meta.prot.qrm_r1.QRM_WBG3.bits.QRM_WB_IGN_R, 128, 2047);
  CHECK_BOUNDARY(ret, meta.prot.qrm_r1.QRM_WBG4.bits.QRM_WB_IGN_GB, 128, 2047);
  CHECK_BOUNDARY(ret, meta.prot.qrm_r1.QRM_WBG4.bits.QRM_WB_IGN_GR, 128, 2047);

  return ret;
}

int32_t CheckTuningCamsysRGBWMReg(const mtk_cam_uapi_meta_raw_stats_cfg& meta) {
  int32_t ret = 0;

  CHECK_BOUNDARY(ret, meta.prot.rgbwm_r1.RGBWM_GEN_CTL.bits.RGBWM_MRG_RT, 0,
                 256);

  return ret;
}

int32_t CheckTuningCamsysTCYReg(const mtk_cam_uapi_meta_raw_stats_cfg& meta) {
  int32_t ret = 0;

  CHECK_BOUNDARY(ret, meta.prot.tcy_r1.TCY_TC_G1.bits.TCY_TC_P1, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_r1.TCY_TC_G1.bits.TCY_TC_P2, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_r1.TCY_TC_G2.bits.TCY_TC_P3, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_r1.TCY_TC_G2.bits.TCY_TC_P4, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_r1.TCY_TC_G3.bits.TCY_TC_P5, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_r1.TCY_TC_G3.bits.TCY_TC_P6, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_r1.TCY_TC_G4.bits.TCY_TC_P7, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_r1.TCY_TC_G4.bits.TCY_TC_P8, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_r1.TCY_TC_G5.bits.TCY_TC_P9, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_r1.TCY_TC_G5.bits.TCY_TC_P10, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_r1.TCY_TC_G6.bits.TCY_TC_P11, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_r1.TCY_TC_G6.bits.TCY_TC_P12, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_r1.TCY_TC_G7.bits.TCY_TC_P13, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_r1.TCY_TC_G7.bits.TCY_TC_P14, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_r1.TCY_TC_G8.bits.TCY_TC_P15, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_r1.TCY_TC_G8.bits.TCY_TC_P16, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_r1.TCY_TC_G9.bits.TCY_TC_P17, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_r1.TCY_TC_G9.bits.TCY_TC_P18, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_r1.TCY_TC_G10.bits.TCY_TC_P19, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_r1.TCY_TC_G10.bits.TCY_TC_P20, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_r1.TCY_TC_G11.bits.TCY_TC_P21, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_r1.TCY_TC_G11.bits.TCY_TC_P22, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_r1.TCY_TC_G12.bits.TCY_TC_P23, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_r1.TCY_TC_G12.bits.TCY_TC_P24, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_r1.TCY_TC_G13.bits.TCY_TC_P25, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_r1.TCY_TC_G13.bits.TCY_TC_P26, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_r1.TCY_TC_G14.bits.TCY_TC_P27, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_r1.TCY_TC_G14.bits.TCY_TC_P28, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_r1.TCY_TC_G15.bits.TCY_TC_P29, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_r1.TCY_TC_G15.bits.TCY_TC_P30, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_r1.TCY_TC_G16.bits.TCY_TC_P31, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_r1.TCY_TC_G16.bits.TCY_TC_P32, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_r1.TCY_TC_G17.bits.TCY_TC_P33, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_r1.TCY_TC_G17.bits.TCY_TC_P34, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_r1.TCY_TC_G18.bits.TCY_TC_P35, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_r1.TCY_TC_G18.bits.TCY_TC_P36, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_r1.TCY_TC_G19.bits.TCY_TC_P37, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_r1.TCY_TC_G19.bits.TCY_TC_P38, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_r1.TCY_TC_G20.bits.TCY_TC_P39, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_r1.TCY_TC_G20.bits.TCY_TC_P40, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_r1.TCY_TC_G21.bits.TCY_TC_P41, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_r1.TCY_TC_G21.bits.TCY_TC_P42, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_r1.TCY_TC_G22.bits.TCY_TC_P43, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_r1.TCY_TC_G22.bits.TCY_TC_P44, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_r1.TCY_TC_G23.bits.TCY_TC_P45, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_r1.TCY_TC_G23.bits.TCY_TC_P46, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_r1.TCY_TC_G24.bits.TCY_TC_P47, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_r1.TCY_TC_G24.bits.TCY_TC_P48, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_r1.TCY_TC_G25.bits.TCY_TC_P49, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_r1.TCY_TC_G25.bits.TCY_TC_P50, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_r1.TCY_TC_G26.bits.TCY_TC_P51, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_r1.TCY_TC_G26.bits.TCY_TC_P52, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_r1.TCY_TC_G27.bits.TCY_TC_P53, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_r1.TCY_TC_G27.bits.TCY_TC_P54, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_r1.TCY_TC_G28.bits.TCY_TC_P55, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_r1.TCY_TC_G28.bits.TCY_TC_P56, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_r1.TCY_TC_G29.bits.TCY_TC_P57, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_r1.TCY_TC_G29.bits.TCY_TC_P58, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_r1.TCY_TC_G30.bits.TCY_TC_P59, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_r1.TCY_TC_G30.bits.TCY_TC_P60, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_r1.TCY_TC_G31.bits.TCY_TC_P61, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_r1.TCY_TC_G31.bits.TCY_TC_P62, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_r1.TCY_TC_G32.bits.TCY_TC_P63, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_r1.TCY_TC_G32.bits.TCY_TC_P64, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_r2.TCY_TC_G1.bits.TCY_TC_P1, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_r2.TCY_TC_G1.bits.TCY_TC_P2, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_r2.TCY_TC_G2.bits.TCY_TC_P3, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_r2.TCY_TC_G2.bits.TCY_TC_P4, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_r2.TCY_TC_G3.bits.TCY_TC_P5, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_r2.TCY_TC_G3.bits.TCY_TC_P6, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_r2.TCY_TC_G4.bits.TCY_TC_P7, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_r2.TCY_TC_G4.bits.TCY_TC_P8, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_r2.TCY_TC_G5.bits.TCY_TC_P9, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_r2.TCY_TC_G5.bits.TCY_TC_P10, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_r2.TCY_TC_G6.bits.TCY_TC_P11, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_r2.TCY_TC_G6.bits.TCY_TC_P12, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_r2.TCY_TC_G7.bits.TCY_TC_P13, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_r2.TCY_TC_G7.bits.TCY_TC_P14, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_r2.TCY_TC_G8.bits.TCY_TC_P15, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_r2.TCY_TC_G8.bits.TCY_TC_P16, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_r2.TCY_TC_G9.bits.TCY_TC_P17, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_r2.TCY_TC_G9.bits.TCY_TC_P18, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_r2.TCY_TC_G10.bits.TCY_TC_P19, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_r2.TCY_TC_G10.bits.TCY_TC_P20, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_r2.TCY_TC_G11.bits.TCY_TC_P21, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_r2.TCY_TC_G11.bits.TCY_TC_P22, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_r2.TCY_TC_G12.bits.TCY_TC_P23, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_r2.TCY_TC_G12.bits.TCY_TC_P24, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_r2.TCY_TC_G13.bits.TCY_TC_P25, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_r2.TCY_TC_G13.bits.TCY_TC_P26, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_r2.TCY_TC_G14.bits.TCY_TC_P27, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_r2.TCY_TC_G14.bits.TCY_TC_P28, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_r2.TCY_TC_G15.bits.TCY_TC_P29, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_r2.TCY_TC_G15.bits.TCY_TC_P30, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_r2.TCY_TC_G16.bits.TCY_TC_P31, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_r2.TCY_TC_G16.bits.TCY_TC_P32, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_r2.TCY_TC_G17.bits.TCY_TC_P33, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_r2.TCY_TC_G17.bits.TCY_TC_P34, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_r2.TCY_TC_G18.bits.TCY_TC_P35, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_r2.TCY_TC_G18.bits.TCY_TC_P36, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_r2.TCY_TC_G19.bits.TCY_TC_P37, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_r2.TCY_TC_G19.bits.TCY_TC_P38, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_r2.TCY_TC_G20.bits.TCY_TC_P39, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_r2.TCY_TC_G20.bits.TCY_TC_P40, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_r2.TCY_TC_G21.bits.TCY_TC_P41, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_r2.TCY_TC_G21.bits.TCY_TC_P42, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_r2.TCY_TC_G22.bits.TCY_TC_P43, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_r2.TCY_TC_G22.bits.TCY_TC_P44, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_r2.TCY_TC_G23.bits.TCY_TC_P45, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_r2.TCY_TC_G23.bits.TCY_TC_P46, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_r2.TCY_TC_G24.bits.TCY_TC_P47, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_r2.TCY_TC_G24.bits.TCY_TC_P48, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_r2.TCY_TC_G25.bits.TCY_TC_P49, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_r2.TCY_TC_G25.bits.TCY_TC_P50, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_r2.TCY_TC_G26.bits.TCY_TC_P51, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_r2.TCY_TC_G26.bits.TCY_TC_P52, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_r2.TCY_TC_G27.bits.TCY_TC_P53, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_r2.TCY_TC_G27.bits.TCY_TC_P54, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_r2.TCY_TC_G28.bits.TCY_TC_P55, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_r2.TCY_TC_G28.bits.TCY_TC_P56, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_r2.TCY_TC_G29.bits.TCY_TC_P57, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_r2.TCY_TC_G29.bits.TCY_TC_P58, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_r2.TCY_TC_G30.bits.TCY_TC_P59, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_r2.TCY_TC_G30.bits.TCY_TC_P60, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_r2.TCY_TC_G31.bits.TCY_TC_P61, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_r2.TCY_TC_G31.bits.TCY_TC_P62, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_r2.TCY_TC_G32.bits.TCY_TC_P63, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_r2.TCY_TC_G32.bits.TCY_TC_P64, 0, 1024);

  return ret;
}

int32_t CheckTuningImgsysCCMReg(const mtk_img_uapi_meta_raw_stats_cfg& meta) {
  int32_t ret = 0;

  CHECK_BOUNDARY(ret, meta.prot.ccm_t1_param.ccm_acc, 6, 11);
  CHECK_BOUNDARY(ret, meta.prot.ccm_t1_param.ccm_cfc_en, 0, 1);
  CHECK_BOUNDARY(ret, meta.prot.ccm_t1.CCM_CTRL.bits.CCM_ACC, 6, 11);

  return ret;
}

int32_t CheckTuningImgsysCNRReg(const mtk_img_uapi_meta_raw_stats_cfg& meta) {
  int32_t ret = 0;

  CHECK_BOUNDARY(ret, meta.prot.cnr_d1_param.cnr_cnr_enc, 0, 1);
  CHECK_BOUNDARY(ret, meta.prot.cnr_d1_param.cnr_spk_en, 0, 1);
  CHECK_BOUNDARY(ret, meta.prot.cnr_d1_param.cnr_mode, 0, 1);
  CHECK_BOUNDARY(ret, meta.prot.cnr_d1_param.cnr_video_mode, 0, 1);
  CHECK_BOUNDARY(ret, meta.prot.cnr_d1_param.cnr_cnr_slk_link, 0, 1);
  CHECK_BOUNDARY(ret, meta.prot.cnr_d1.CNR_CNR_YLUT2.bits.CNR_CNR_Y_SCALE_CPY0,
                 0, 16);
  CHECK_BOUNDARY(ret, meta.prot.cnr_d1.CNR_CNR_YLUT2.bits.CNR_CNR_Y_SCALE_CPY1,
                 0, 16);
  CHECK_BOUNDARY(ret, meta.prot.cnr_d1.CNR_CNR_YLUT2.bits.CNR_CNR_Y_SCALE_CPY2,
                 0, 16);
  CHECK_BOUNDARY(ret, meta.prot.cnr_d1.CNR_CNR_YLUT2.bits.CNR_CNR_Y_SCALE_CPY3,
                 0, 16);
  CHECK_BOUNDARY_SIGN(
      ret, 5, meta.prot.cnr_d1.CNR_CNR_YLUT3.bits.CNR_CNR_Y_SCALE_SP0, -15, 15);
  CHECK_BOUNDARY_SIGN(
      ret, 5, meta.prot.cnr_d1.CNR_CNR_YLUT3.bits.CNR_CNR_Y_SCALE_SP1, -15, 15);
  CHECK_BOUNDARY_SIGN(
      ret, 5, meta.prot.cnr_d1.CNR_CNR_YLUT3.bits.CNR_CNR_Y_SCALE_SP2, -15, 15);
  CHECK_BOUNDARY_SIGN(
      ret, 5, meta.prot.cnr_d1.CNR_CNR_YLUT3.bits.CNR_CNR_Y_SCALE_SP3, -15, 15);
  CHECK_BOUNDARY(ret, meta.prot.cnr_d1.CNR_CNR_CBLD.bits.CNR_CNR_C_BLD, 0, 64);
  CHECK_BOUNDARY(ret, meta.prot.cnr_d1.CNR_CNR_CBLD.bits.CNR_CNR_C_SM_EDGE_STR,
                 0, 4);
  CHECK_BOUNDARY(ret, meta.prot.cnr_d1.CNR_CNR_MED2.bits.CNR_SPK_LCL_LV, 0, 16);
  CHECK_BOUNDARY(ret, meta.prot.cnr_d1.CNR_CNR_MED2.bits.CNR_SPK_SCL_LV, 0, 16);
  CHECK_BOUNDARY(ret, meta.prot.cnr_d1.CNR_CNR_MED3.bits.CNR_SPK_NCL_LV, 0, 16);
  CHECK_BOUNDARY(ret, meta.prot.cnr_d1.CNR_CNR_MED7.bits.CNR_SPK_LCL_LV_CEN, 0,
                 16);
  CHECK_BOUNDARY(ret, meta.prot.cnr_d1.CNR_CNR_MED7.bits.CNR_SPK_SCL_LV_CEN, 0,
                 16);
  CHECK_BOUNDARY(ret, meta.prot.cnr_d1.CNR_CNR_MED7.bits.CNR_SPK_NCL_LV_CEN, 0,
                 16);
  CHECK_BOUNDARY(ret, meta.prot.cnr_d1.CNR_CNR_MED10.bits.CNR_SPK_LM_WT, 0, 8);
  CHECK_BOUNDARY(ret, meta.prot.cnr_d1.CNR_ABF_CON1.bits.CNR_ABF_BIL_IDX, 0, 4);
  CHECK_BOUNDARY(ret, meta.prot.cnr_d1.CNR_ABF_CON1.bits.CNR_ABF_NSR_IDX, 0, 5);
  CHECK_BOUNDARY(ret, meta.prot.cnr_d1.CNR_BOK_TUN.bits.CNR_BOK_BLUR_SHIFT, 0,
                 2);
  CHECK_BOUNDARY(ret, meta.prot.cnr_d1.CNR_BOK_TUN.bits.CNR_BOK_BLUR_MAX, 0,
                 14);
  CHECK_BOUNDARY(ret, meta.prot.cnr_d1.CNR_BOK_A_TBL00.bits.CNR_BOK_ALPHA_TBL00,
                 0, 64);
  CHECK_BOUNDARY(ret, meta.prot.cnr_d1.CNR_BOK_A_TBL00.bits.CNR_BOK_ALPHA_TBL01,
                 0, 64);
  CHECK_BOUNDARY(ret, meta.prot.cnr_d1.CNR_BOK_A_TBL00.bits.CNR_BOK_ALPHA_TBL02,
                 0, 64);
  CHECK_BOUNDARY(ret, meta.prot.cnr_d1.CNR_BOK_A_TBL00.bits.CNR_BOK_ALPHA_TBL03,
                 0, 64);
  CHECK_BOUNDARY(ret, meta.prot.cnr_d1.CNR_BOK_A_TBL01.bits.CNR_BOK_ALPHA_TBL04,
                 0, 64);
  CHECK_BOUNDARY(ret, meta.prot.cnr_d1.CNR_BOK_A_TBL01.bits.CNR_BOK_ALPHA_TBL05,
                 0, 64);
  CHECK_BOUNDARY(ret, meta.prot.cnr_d1.CNR_BOK_A_TBL01.bits.CNR_BOK_ALPHA_TBL06,
                 0, 64);
  CHECK_BOUNDARY(ret, meta.prot.cnr_d1.CNR_BOK_A_TBL01.bits.CNR_BOK_ALPHA_TBL07,
                 0, 64);
  CHECK_BOUNDARY(ret, meta.prot.cnr_d1.CNR_BOK_A_TBL02.bits.CNR_BOK_ALPHA_TBL08,
                 0, 64);
  CHECK_BOUNDARY(ret, meta.prot.cnr_d1.CNR_BOK_A_TBL02.bits.CNR_BOK_ALPHA_TBL09,
                 0, 64);
  CHECK_BOUNDARY(ret, meta.prot.cnr_d1.CNR_BOK_A_TBL02.bits.CNR_BOK_ALPHA_TBL10,
                 0, 64);
  CHECK_BOUNDARY(ret, meta.prot.cnr_d1.CNR_BOK_A_TBL02.bits.CNR_BOK_ALPHA_TBL11,
                 0, 64);
  CHECK_BOUNDARY(ret, meta.prot.cnr_d1.CNR_BOK_A_TBL03.bits.CNR_BOK_ALPHA_TBL12,
                 0, 64);
  CHECK_BOUNDARY(ret, meta.prot.cnr_d1.CNR_BOK_A_TBL03.bits.CNR_BOK_ALPHA_TBL13,
                 0, 64);
  CHECK_BOUNDARY(ret, meta.prot.cnr_d1.CNR_BOK_A_TBL03.bits.CNR_BOK_ALPHA_TBL14,
                 0, 64);
  CHECK_BOUNDARY(ret, meta.prot.cnr_d1.CNR_BOK_A_TBL03.bits.CNR_BOK_ALPHA_TBL15,
                 0, 64);
  CHECK_BOUNDARY(ret, meta.prot.cnr_d1.CNR_BOK_A_TBL04.bits.CNR_BOK_ALPHA_TBL16,
                 0, 64);
  CHECK_BOUNDARY(ret, meta.prot.cnr_d1.CNR_BOK_A_TBL04.bits.CNR_BOK_ALPHA_TBL17,
                 0, 64);
  CHECK_BOUNDARY(ret, meta.prot.cnr_d1.CNR_BOK_A_TBL04.bits.CNR_BOK_ALPHA_TBL18,
                 0, 64);
  CHECK_BOUNDARY(ret, meta.prot.cnr_d1.CNR_BOK_A_TBL04.bits.CNR_BOK_ALPHA_TBL19,
                 0, 64);
  CHECK_BOUNDARY(ret, meta.prot.cnr_d1.CNR_BOK_A_TBL05.bits.CNR_BOK_ALPHA_TBL20,
                 0, 64);
  CHECK_BOUNDARY(ret, meta.prot.cnr_d1.CNR_BOK_A_TBL05.bits.CNR_BOK_ALPHA_TBL21,
                 0, 64);
  CHECK_BOUNDARY(ret, meta.prot.cnr_d1.CNR_BOK_A_TBL05.bits.CNR_BOK_ALPHA_TBL22,
                 0, 64);
  CHECK_BOUNDARY(ret, meta.prot.cnr_d1.CNR_BOK_A_TBL05.bits.CNR_BOK_ALPHA_TBL23,
                 0, 64);
  CHECK_BOUNDARY(ret, meta.prot.cnr_d1.CNR_BOK_A_TBL06.bits.CNR_BOK_ALPHA_TBL24,
                 0, 64);
  CHECK_BOUNDARY(ret, meta.prot.cnr_d1.CNR_BOK_A_TBL06.bits.CNR_BOK_ALPHA_TBL25,
                 0, 64);
  CHECK_BOUNDARY(ret, meta.prot.cnr_d1.CNR_BOK_A_TBL06.bits.CNR_BOK_ALPHA_TBL26,
                 0, 64);
  CHECK_BOUNDARY(ret, meta.prot.cnr_d1.CNR_BOK_A_TBL06.bits.CNR_BOK_ALPHA_TBL27,
                 0, 64);
  CHECK_BOUNDARY(ret, meta.prot.cnr_d1.CNR_BOK_A_TBL07.bits.CNR_BOK_ALPHA_TBL28,
                 0, 64);
  CHECK_BOUNDARY(ret, meta.prot.cnr_d1.CNR_BOK_A_TBL07.bits.CNR_BOK_ALPHA_TBL29,
                 0, 64);
  CHECK_BOUNDARY(ret, meta.prot.cnr_d1.CNR_BOK_A_TBL07.bits.CNR_BOK_ALPHA_TBL30,
                 0, 64);
  CHECK_BOUNDARY(ret, meta.prot.cnr_d1.CNR_BOK_A_TBL07.bits.CNR_BOK_ALPHA_TBL31,
                 0, 64);
  CHECK_BOUNDARY(ret, meta.prot.cnr_d1.CNR_BOK_A_TBL08.bits.CNR_BOK_ALPHA_TBL32,
                 0, 64);
  CHECK_BOUNDARY(ret, meta.prot.cnr_d1.CNR_BOK_A_TBL08.bits.CNR_BOK_ALPHA_TBL33,
                 0, 64);
  CHECK_BOUNDARY(ret, meta.prot.cnr_d1.CNR_BOK_A_TBL08.bits.CNR_BOK_ALPHA_TBL34,
                 0, 64);
  CHECK_BOUNDARY(ret, meta.prot.cnr_d1.CNR_BOK_A_TBL08.bits.CNR_BOK_ALPHA_TBL35,
                 0, 64);
  CHECK_BOUNDARY(ret, meta.prot.cnr_d1.CNR_BOK_A_TBL09.bits.CNR_BOK_ALPHA_TBL36,
                 0, 64);
  CHECK_BOUNDARY(ret, meta.prot.cnr_d1.CNR_BOK_A_TBL09.bits.CNR_BOK_ALPHA_TBL37,
                 0, 64);
  CHECK_BOUNDARY(ret, meta.prot.cnr_d1.CNR_BOK_A_TBL09.bits.CNR_BOK_ALPHA_TBL38,
                 0, 64);
  CHECK_BOUNDARY(ret, meta.prot.cnr_d1.CNR_BOK_A_TBL09.bits.CNR_BOK_ALPHA_TBL39,
                 0, 64);
  CHECK_BOUNDARY(ret, meta.prot.cnr_d1.CNR_BOK_A_TBL10.bits.CNR_BOK_ALPHA_TBL40,
                 0, 64);
  CHECK_BOUNDARY(ret, meta.prot.cnr_d1.CNR_BOK_A_TBL10.bits.CNR_BOK_ALPHA_TBL41,
                 0, 64);
  CHECK_BOUNDARY(ret, meta.prot.cnr_d1.CNR_BOK_A_TBL10.bits.CNR_BOK_ALPHA_TBL42,
                 0, 64);
  CHECK_BOUNDARY(ret, meta.prot.cnr_d1.CNR_BOK_A_TBL10.bits.CNR_BOK_ALPHA_TBL43,
                 0, 64);
  CHECK_BOUNDARY(ret, meta.prot.cnr_d1.CNR_BOK_A_TBL11.bits.CNR_BOK_ALPHA_TBL44,
                 0, 64);
  CHECK_BOUNDARY(ret, meta.prot.cnr_d1.CNR_BOK_A_TBL11.bits.CNR_BOK_ALPHA_TBL45,
                 0, 64);
  CHECK_BOUNDARY(ret, meta.prot.cnr_d1.CNR_BOK_A_TBL11.bits.CNR_BOK_ALPHA_TBL46,
                 0, 64);
  CHECK_BOUNDARY(ret, meta.prot.cnr_d1.CNR_BOK_A_TBL11.bits.CNR_BOK_ALPHA_TBL47,
                 0, 64);
  CHECK_BOUNDARY(ret, meta.prot.cnr_d1.CNR_BOK_A_TBL12.bits.CNR_BOK_ALPHA_TBL48,
                 0, 64);
  CHECK_BOUNDARY(ret, meta.prot.cnr_d1.CNR_BOK_A_TBL12.bits.CNR_BOK_ALPHA_TBL49,
                 0, 64);
  CHECK_BOUNDARY(ret, meta.prot.cnr_d1.CNR_BOK_A_TBL12.bits.CNR_BOK_ALPHA_TBL50,
                 0, 64);
  CHECK_BOUNDARY(ret, meta.prot.cnr_d1.CNR_BOK_A_TBL12.bits.CNR_BOK_ALPHA_TBL51,
                 0, 64);
  CHECK_BOUNDARY(ret, meta.prot.cnr_d1.CNR_BOK_A_TBL13.bits.CNR_BOK_ALPHA_TBL52,
                 0, 64);
  CHECK_BOUNDARY(ret, meta.prot.cnr_d1.CNR_BOK_A_TBL13.bits.CNR_BOK_ALPHA_TBL53,
                 0, 64);
  CHECK_BOUNDARY(ret, meta.prot.cnr_d1.CNR_BOK_A_TBL13.bits.CNR_BOK_ALPHA_TBL54,
                 0, 64);
  CHECK_BOUNDARY(ret, meta.prot.cnr_d1.CNR_BOK_A_TBL13.bits.CNR_BOK_ALPHA_TBL55,
                 0, 64);
  CHECK_BOUNDARY(ret, meta.prot.cnr_d1.CNR_BOK_A_TBL14.bits.CNR_BOK_ALPHA_TBL56,
                 0, 64);
  CHECK_BOUNDARY(ret, meta.prot.cnr_d1.CNR_BOK_A_TBL14.bits.CNR_BOK_ALPHA_TBL57,
                 0, 64);
  CHECK_BOUNDARY(ret, meta.prot.cnr_d1.CNR_BOK_A_TBL14.bits.CNR_BOK_ALPHA_TBL58,
                 0, 64);
  CHECK_BOUNDARY(ret, meta.prot.cnr_d1.CNR_BOK_A_TBL14.bits.CNR_BOK_ALPHA_TBL59,
                 0, 64);
  CHECK_BOUNDARY(ret, meta.prot.cnr_d1.CNR_BOK_A_TBL15.bits.CNR_BOK_ALPHA_TBL60,
                 0, 64);
  CHECK_BOUNDARY(ret, meta.prot.cnr_d1.CNR_BOK_A_TBL15.bits.CNR_BOK_ALPHA_TBL61,
                 0, 64);
  CHECK_BOUNDARY(ret, meta.prot.cnr_d1.CNR_BOK_A_TBL15.bits.CNR_BOK_ALPHA_TBL62,
                 0, 64);
  CHECK_BOUNDARY(ret, meta.prot.cnr_d1.CNR_BOK_A_TBL15.bits.CNR_BOK_ALPHA_TBL63,
                 0, 64);
  CHECK_BOUNDARY(
      ret, meta.prot.cnr_d1.CNR_BOK_PD_TBL00.bits.CNR_BOK_PLT_D_TBL00, 0, 16);
  CHECK_BOUNDARY(
      ret, meta.prot.cnr_d1.CNR_BOK_PD_TBL00.bits.CNR_BOK_PLT_D_TBL01, 0, 16);
  CHECK_BOUNDARY(
      ret, meta.prot.cnr_d1.CNR_BOK_PD_TBL00.bits.CNR_BOK_PLT_D_TBL02, 0, 16);
  CHECK_BOUNDARY(
      ret, meta.prot.cnr_d1.CNR_BOK_PD_TBL00.bits.CNR_BOK_PLT_D_TBL03, 0, 16);
  CHECK_BOUNDARY(
      ret, meta.prot.cnr_d1.CNR_BOK_PD_TBL00.bits.CNR_BOK_PLT_D_TBL04, 0, 16);
  CHECK_BOUNDARY(
      ret, meta.prot.cnr_d1.CNR_BOK_PD_TBL00.bits.CNR_BOK_PLT_D_TBL05, 0, 16);
  CHECK_BOUNDARY(
      ret, meta.prot.cnr_d1.CNR_BOK_PD_TBL01.bits.CNR_BOK_PLT_D_TBL06, 0, 16);
  CHECK_BOUNDARY(
      ret, meta.prot.cnr_d1.CNR_BOK_PD_TBL01.bits.CNR_BOK_PLT_D_TBL07, 0, 16);
  CHECK_BOUNDARY(
      ret, meta.prot.cnr_d1.CNR_BOK_PD_TBL01.bits.CNR_BOK_PLT_D_TBL08, 0, 16);
  CHECK_BOUNDARY(
      ret, meta.prot.cnr_d1.CNR_BOK_PD_TBL01.bits.CNR_BOK_PLT_D_TBL09, 0, 16);
  CHECK_BOUNDARY(
      ret, meta.prot.cnr_d1.CNR_BOK_PD_TBL01.bits.CNR_BOK_PLT_D_TBL10, 0, 16);
  CHECK_BOUNDARY(
      ret, meta.prot.cnr_d1.CNR_BOK_PD_TBL01.bits.CNR_BOK_PLT_D_TBL11, 0, 16);
  CHECK_BOUNDARY(
      ret, meta.prot.cnr_d1.CNR_BOK_PD_TBL02.bits.CNR_BOK_PLT_D_TBL12, 0, 16);
  CHECK_BOUNDARY(
      ret, meta.prot.cnr_d1.CNR_BOK_PD_TBL02.bits.CNR_BOK_PLT_D_TBL13, 0, 16);
  CHECK_BOUNDARY(
      ret, meta.prot.cnr_d1.CNR_BOK_PD_TBL02.bits.CNR_BOK_PLT_D_TBL14, 0, 16);
  CHECK_BOUNDARY(
      ret, meta.prot.cnr_d1.CNR_BOK_PD_TBL02.bits.CNR_BOK_PLT_D_TBL15, 0, 16);
  CHECK_BOUNDARY(
      ret, meta.prot.cnr_d1.CNR_BOK_PS_TBL00.bits.CNR_BOK_PLT_S_TBL00, 0, 16);
  CHECK_BOUNDARY(
      ret, meta.prot.cnr_d1.CNR_BOK_PS_TBL00.bits.CNR_BOK_PLT_S_TBL01, 0, 16);
  CHECK_BOUNDARY(
      ret, meta.prot.cnr_d1.CNR_BOK_PS_TBL00.bits.CNR_BOK_PLT_S_TBL02, 0, 16);
  CHECK_BOUNDARY(
      ret, meta.prot.cnr_d1.CNR_BOK_PS_TBL00.bits.CNR_BOK_PLT_S_TBL03, 0, 16);
  CHECK_BOUNDARY(
      ret, meta.prot.cnr_d1.CNR_BOK_PS_TBL00.bits.CNR_BOK_PLT_S_TBL04, 0, 16);
  CHECK_BOUNDARY(
      ret, meta.prot.cnr_d1.CNR_BOK_PS_TBL00.bits.CNR_BOK_PLT_S_TBL05, 0, 16);
  CHECK_BOUNDARY(
      ret, meta.prot.cnr_d1.CNR_BOK_PS_TBL01.bits.CNR_BOK_PLT_S_TBL06, 0, 16);
  CHECK_BOUNDARY(
      ret, meta.prot.cnr_d1.CNR_BOK_PS_TBL01.bits.CNR_BOK_PLT_S_TBL07, 0, 16);
  CHECK_BOUNDARY(
      ret, meta.prot.cnr_d1.CNR_BOK_PS_TBL01.bits.CNR_BOK_PLT_S_TBL08, 0, 16);
  CHECK_BOUNDARY(
      ret, meta.prot.cnr_d1.CNR_BOK_PS_TBL01.bits.CNR_BOK_PLT_S_TBL09, 0, 16);
  CHECK_BOUNDARY(
      ret, meta.prot.cnr_d1.CNR_BOK_PS_TBL01.bits.CNR_BOK_PLT_S_TBL10, 0, 16);
  CHECK_BOUNDARY(
      ret, meta.prot.cnr_d1.CNR_BOK_PS_TBL01.bits.CNR_BOK_PLT_S_TBL11, 0, 16);
  CHECK_BOUNDARY(
      ret, meta.prot.cnr_d1.CNR_BOK_PS_TBL02.bits.CNR_BOK_PLT_S_TBL12, 0, 16);
  CHECK_BOUNDARY(
      ret, meta.prot.cnr_d1.CNR_BOK_PS_TBL02.bits.CNR_BOK_PLT_S_TBL13, 0, 16);
  CHECK_BOUNDARY(
      ret, meta.prot.cnr_d1.CNR_BOK_PS_TBL02.bits.CNR_BOK_PLT_S_TBL14, 0, 16);
  CHECK_BOUNDARY(
      ret, meta.prot.cnr_d1.CNR_BOK_PS_TBL02.bits.CNR_BOK_PLT_S_TBL15, 0, 16);

  return ret;
}

int32_t CheckTuningImgsysDMReg(const mtk_img_uapi_meta_raw_stats_cfg& meta) {
  int32_t ret = 0;

  CHECK_BOUNDARY(ret, meta.prot.dm_t1.DM_INTP_CRS.bits.DM_CDG_RAT, 0, 16);
  CHECK_BOUNDARY(ret, meta.prot.dm_t1.DM_NR_STR.bits.DM_N2_STR, 0, 16);
  CHECK_BOUNDARY(ret, meta.prot.dm_t1.DM_NR_STR.bits.DM_N1_STR, 0, 16);
  CHECK_BOUNDARY(ret, meta.prot.dm_t1.DM_NR_STR.bits.DM_N0_STR, 0, 16);
  CHECK_BOUNDARY(ret, meta.prot.dm_t1.DM_NR_STR.bits.DM_XTK_RAT, 0, 16);
  CHECK_BOUNDARY(ret, meta.prot.dm_t1.DM_DSB.bits.DM_SC_RAT, 0, 16);
  CHECK_BOUNDARY(ret, meta.prot.dm_t1.DM_DSB.bits.DM_SL_RAT, 0, 16);
  CHECK_BOUNDARY(ret, meta.prot.dm_t1.DM_EST_CTL.bits.DM_P1_BLD, 0, 16);
  CHECK_BOUNDARY(ret, meta.prot.dm_t1.DM_EE.bits.DM_HPOS_GN, 0, 16);
  CHECK_BOUNDARY(ret, meta.prot.dm_t1.DM_EE.bits.DM_HNEG_GN, 0, 16);
  CHECK_BOUNDARY(ret, meta.prot.dm_t1.DM_LMT.bits.DM_LMT_UPB, 128, 255);
  CHECK_BOUNDARY(ret, meta.prot.dm_t1.DM_LMT.bits.DM_LMT_LWB, 0, 128);
  CHECK_BOUNDARY(ret, meta.prot.dm_t1.DM_RCCC.bits.DM_RCDM_SL, 1, 2048);
  CHECK_BOUNDARY(ret, meta.prot.dm_t1.DM_HFD_1.bits.DM_HFD_CDG_SL, 0, 10);
  CHECK_BOUNDARY(ret, meta.prot.dm_t1.DM_HFD_1.bits.DM_HFD_DGRD_SL, 0, 10);
  CHECK_BOUNDARY(ret, meta.prot.dm_t1.DM_HFD_2.bits.DM_HFD_STR, 0, 8);

  return ret;
}

int32_t CheckTuningImgsysDRZ8TReg(const mtk_img_uapi_meta_raw_stats_cfg& meta) {
  int32_t ret = 0;

  CHECK_BOUNDARY(ret, meta.prot.drz8t_p1a_param.drz8t_c42_filt_dis, 0, 1);
  CHECK_BOUNDARY(ret, meta.prot.drz8t_p1b_param.drz8t_c42_filt_dis, 0, 1);

  return ret;
}

int32_t CheckTuningImgsysDRZF2NReg(
    const mtk_img_uapi_meta_raw_stats_cfg& meta) {
  int32_t ret = 0;

  CHECK_BOUNDARY(ret, meta.prot.drzf2n_t1_param.drzf2n_hori_tbl_sel, 0, 5);
  CHECK_BOUNDARY(ret, meta.prot.drzf2n_t1_param.drzf2n_vert_tbl_sel, 0, 5);
  CHECK_BOUNDARY(
      ret, meta.prot.drzf2n_t1.DRZF2N_CONTROL.bits.DRZF2N_HORI_TBL_SEL, 0, 5);
  CHECK_BOUNDARY(
      ret, meta.prot.drzf2n_t1.DRZF2N_CONTROL.bits.DRZF2N_VERT_TBL_SEL, 0, 5);

  return ret;
}

int32_t CheckTuningImgsysDRZH2NReg(
    const mtk_img_uapi_meta_raw_stats_cfg& meta) {
  int32_t ret = 0;

  CHECK_BOUNDARY(ret, meta.prot.drzh2n_t1_param.drzh2n_hori_tbl_sel, 0, 5);
  CHECK_BOUNDARY(ret, meta.prot.drzh2n_t1_param.drzh2n_vert_tbl_sel, 0, 5);
  CHECK_BOUNDARY(ret, meta.prot.drzh2n_t2_param.drzh2n_hori_tbl_sel, 0, 5);
  CHECK_BOUNDARY(ret, meta.prot.drzh2n_t2_param.drzh2n_vert_tbl_sel, 0, 5);
  CHECK_BOUNDARY(ret, meta.prot.drzh2n_t3_param.drzh2n_hori_tbl_sel, 0, 5);
  CHECK_BOUNDARY(ret, meta.prot.drzh2n_t3_param.drzh2n_vert_tbl_sel, 0, 5);
  CHECK_BOUNDARY(ret, meta.prot.drzh2n_t4_param.drzh2n_hori_tbl_sel, 0, 5);
  CHECK_BOUNDARY(ret, meta.prot.drzh2n_t4_param.drzh2n_vert_tbl_sel, 0, 5);
  CHECK_BOUNDARY(ret, meta.prot.drzh2n_t5_param.drzh2n_hori_tbl_sel, 0, 5);
  CHECK_BOUNDARY(ret, meta.prot.drzh2n_t5_param.drzh2n_vert_tbl_sel, 0, 5);
  CHECK_BOUNDARY(ret, meta.prot.drzh2n_t6_param.drzh2n_hori_tbl_sel, 0, 5);
  CHECK_BOUNDARY(ret, meta.prot.drzh2n_t6_param.drzh2n_vert_tbl_sel, 0, 5);
  CHECK_BOUNDARY(ret, meta.prot.drzh2n_t7_param.drzh2n_hori_tbl_sel, 0, 5);
  CHECK_BOUNDARY(ret, meta.prot.drzh2n_t7_param.drzh2n_vert_tbl_sel, 0, 5);
  CHECK_BOUNDARY(ret, meta.prot.drzh2n_t8_param.drzh2n_hori_tbl_sel, 0, 5);
  CHECK_BOUNDARY(ret, meta.prot.drzh2n_t8_param.drzh2n_vert_tbl_sel, 0, 5);
  CHECK_BOUNDARY(ret, meta.prot.drzh2n_t9_param.drzh2n_hori_tbl_sel, 0, 5);
  CHECK_BOUNDARY(ret, meta.prot.drzh2n_t9_param.drzh2n_vert_tbl_sel, 0, 5);
  CHECK_BOUNDARY(ret, meta.prot.drzh2n_d1_param.drzh2n_hori_tbl_sel, 0, 5);
  CHECK_BOUNDARY(ret, meta.prot.drzh2n_d1_param.drzh2n_vert_tbl_sel, 0, 5);
  CHECK_BOUNDARY(ret, meta.prot.drzh2n_d2_param.drzh2n_hori_tbl_sel, 0, 5);
  CHECK_BOUNDARY(ret, meta.prot.drzh2n_d2_param.drzh2n_vert_tbl_sel, 0, 5);
  CHECK_BOUNDARY(
      ret, meta.prot.drzh2n_t1.DRZH2N_CONTROL.bits.DRZH2N_HORI_TBL_SEL, 0, 5);
  CHECK_BOUNDARY(
      ret, meta.prot.drzh2n_t1.DRZH2N_CONTROL.bits.DRZH2N_VERT_TBL_SEL, 0, 5);
  CHECK_BOUNDARY(
      ret, meta.prot.drzh2n_t2.DRZH2N_CONTROL.bits.DRZH2N_HORI_TBL_SEL, 0, 5);
  CHECK_BOUNDARY(
      ret, meta.prot.drzh2n_t2.DRZH2N_CONTROL.bits.DRZH2N_VERT_TBL_SEL, 0, 5);
  CHECK_BOUNDARY(
      ret, meta.prot.drzh2n_t3.DRZH2N_CONTROL.bits.DRZH2N_HORI_TBL_SEL, 0, 5);
  CHECK_BOUNDARY(
      ret, meta.prot.drzh2n_t3.DRZH2N_CONTROL.bits.DRZH2N_VERT_TBL_SEL, 0, 5);
  CHECK_BOUNDARY(
      ret, meta.prot.drzh2n_t4.DRZH2N_CONTROL.bits.DRZH2N_HORI_TBL_SEL, 0, 5);
  CHECK_BOUNDARY(
      ret, meta.prot.drzh2n_t4.DRZH2N_CONTROL.bits.DRZH2N_VERT_TBL_SEL, 0, 5);
  CHECK_BOUNDARY(
      ret, meta.prot.drzh2n_t5.DRZH2N_CONTROL.bits.DRZH2N_HORI_TBL_SEL, 0, 5);
  CHECK_BOUNDARY(
      ret, meta.prot.drzh2n_t5.DRZH2N_CONTROL.bits.DRZH2N_VERT_TBL_SEL, 0, 5);
  CHECK_BOUNDARY(
      ret, meta.prot.drzh2n_t6.DRZH2N_CONTROL.bits.DRZH2N_HORI_TBL_SEL, 0, 5);
  CHECK_BOUNDARY(
      ret, meta.prot.drzh2n_t6.DRZH2N_CONTROL.bits.DRZH2N_VERT_TBL_SEL, 0, 5);
  CHECK_BOUNDARY(
      ret, meta.prot.drzh2n_t7.DRZH2N_CONTROL.bits.DRZH2N_HORI_TBL_SEL, 0, 5);
  CHECK_BOUNDARY(
      ret, meta.prot.drzh2n_t7.DRZH2N_CONTROL.bits.DRZH2N_VERT_TBL_SEL, 0, 5);
  CHECK_BOUNDARY(
      ret, meta.prot.drzh2n_t8.DRZH2N_CONTROL.bits.DRZH2N_HORI_TBL_SEL, 0, 5);
  CHECK_BOUNDARY(
      ret, meta.prot.drzh2n_t8.DRZH2N_CONTROL.bits.DRZH2N_VERT_TBL_SEL, 0, 5);
  CHECK_BOUNDARY(
      ret, meta.prot.drzh2n_t9.DRZH2N_CONTROL.bits.DRZH2N_HORI_TBL_SEL, 0, 5);
  CHECK_BOUNDARY(
      ret, meta.prot.drzh2n_t9.DRZH2N_CONTROL.bits.DRZH2N_VERT_TBL_SEL, 0, 5);
  CHECK_BOUNDARY(
      ret, meta.prot.drzh2n_d1.DRZH2N_CONTROL.bits.DRZH2N_HORI_TBL_SEL, 0, 5);
  CHECK_BOUNDARY(
      ret, meta.prot.drzh2n_d1.DRZH2N_CONTROL.bits.DRZH2N_VERT_TBL_SEL, 0, 5);
  CHECK_BOUNDARY(
      ret, meta.prot.drzh2n_d2.DRZH2N_CONTROL.bits.DRZH2N_HORI_TBL_SEL, 0, 5);
  CHECK_BOUNDARY(
      ret, meta.prot.drzh2n_d2.DRZH2N_CONTROL.bits.DRZH2N_VERT_TBL_SEL, 0, 5);

  return ret;
}

int32_t CheckTuningImgsysDRZS4NReg(
    const mtk_img_uapi_meta_raw_stats_cfg& meta) {
  int32_t ret = 0;

  CHECK_BOUNDARY(ret, meta.prot.drzs4n_t1_param.drzs4n_hori_tbl_sel, 0, 6);
  CHECK_BOUNDARY(ret, meta.prot.drzs4n_t1_param.drzs4n_vert_tbl_sel, 0, 6);
  CHECK_BOUNDARY(
      ret, meta.prot.drzs4n_t1.DRZS4N_CONTROL.bits.DRZS4N_HORI_TBL_SEL, 0, 6);
  CHECK_BOUNDARY(
      ret, meta.prot.drzs4n_t1.DRZS4N_CONTROL.bits.DRZS4N_VERT_TBL_SEL, 0, 6);

  return ret;
}

int32_t CheckTuningImgsysEEReg(const mtk_img_uapi_meta_raw_stats_cfg& meta) {
  int32_t ret = 0;

  CHECK_BOUNDARY(ret, meta.prot.ee_d1.EE_TOP_CTRL.bits.EE_OUT_EDGE_SEL, 0, 1);
  CHECK_BOUNDARY(ret, meta.prot.ee_d1.EE_BLND_CTRL_2.bits.EE_HX_ISO_BLND_RAT, 0,
                 16);
  CHECK_BOUNDARY_SIGN(ret, 4, meta.prot.ee_d1.EE_CE_SL_CTRL.bits.EE_CE_SLMOD_Y1,
                      -7, 7);
  CHECK_BOUNDARY_SIGN(ret, 4, meta.prot.ee_d1.EE_CE_SL_CTRL.bits.EE_CE_SLMOD_Y2,
                      -7, 7);
  CHECK_BOUNDARY(ret, meta.prot.ee_d1.EE_CBOOST_CTRL_2.bits.EE_CBOOST_YCONST, 1,
                 255);

  return ret;
}

int32_t CheckTuningImgsysLSCReg(const mtk_img_uapi_meta_raw_stats_cfg& meta) {
  int32_t ret = 0;

  // CHECK_BOUNDARY(ret, meta.prot.lsc_param.lsc_sdblk_min_gain1x_en, 0, 1);

  return ret;
}

int32_t CheckTuningImgsysLTMSReg(const mtk_img_uapi_meta_raw_stats_cfg& meta) {
  int32_t ret = 0;

  CHECK_BOUNDARY(ret, meta.prot.ltms_t1_param.ltms_gamma_en, 0, 1);
  CHECK_BOUNDARY(
      ret,
      meta.prot.ltms_t1.LTMS_MAX_DIV.bits.LTMS_CLIP_TH_ALPHA_BASE_SHIFT_BIT, 0,
      28);
  CHECK_BOUNDARY(ret, meta.prot.ltms_t1.LTMS_BLKHIST_INT.bits.LTMS_BLKHIST_INT1,
                 1, 16383);
  CHECK_BOUNDARY(ret, meta.prot.ltms_t1.LTMS_BLKHIST_INT.bits.LTMS_BLKHIST_INT2,
                 1, 16383);
  CHECK_BOUNDARY(ret, meta.prot.ltms_t1.LTMS_CLIP_TH_CAL.bits.LTMS_CLP_HLTHD, 0,
                 1024);
  CHECK_BOUNDARY(ret, meta.prot.ltms_t1.LTMS_GLBHIST_INT.bits.LTMS_GLBHIST_INT,
                 1, 32767);

  return ret;
}

int32_t CheckTuningImgsysMEMMReg(const mtk_img_uapi_meta_raw_stats_cfg& meta) {
  int32_t ret = 0;

  CHECK_BOUNDARY(ret, meta.prot.memm_e1_param.memm_gyro_mv_valid, 0, 1);
  CHECK_BOUNDARY(ret, meta.prot.memm_e1_param.memm_gyro_mv_to_hmgf_en, 0, 1);
  CHECK_BOUNDARY(ret, meta.prot.memm_e1_param.memm_inl_var_nonconf_en, 0, 1);
  CHECK_BOUNDARY(
      ret, meta.prot.memm_e1.MEMM_CONF_PARAM1.bits.MEMM_CONF_INLIER_CNT_Y0, 0,
      256);
  CHECK_BOUNDARY(
      ret, meta.prot.memm_e1.MEMM_CONF_PARAM2.bits.MEMM_CONF_INLIER_CNT_SLOPE,
      0, 256);
  CHECK_BOUNDARY(
      ret, meta.prot.memm_e1.MEMM_CONF_PARAM3.bits.MEMM_CONF_INLIER_RTO_LX0, 0,
      256);
  CHECK_BOUNDARY(
      ret, meta.prot.memm_e1.MEMM_CONF_PARAM3.bits.MEMM_CONF_INLIER_RTO_LY0, 0,
      256);
  CHECK_BOUNDARY(
      ret, meta.prot.memm_e1.MEMM_CONF_PARAM4.bits.MEMM_CONF_INLIER_RTO_LSLOPE,
      0, 256);
  CHECK_BOUNDARY(
      ret, meta.prot.memm_e1.MEMM_CONF_PARAM5.bits.MEMM_CONF_INLIER_RTO_HX0, 0,
      256);
  CHECK_BOUNDARY(
      ret, meta.prot.memm_e1.MEMM_CONF_PARAM5.bits.MEMM_CONF_INLIER_RTO_HY0, 0,
      256);
  CHECK_BOUNDARY(
      ret, meta.prot.memm_e1.MEMM_CONF_PARAM6.bits.MEMM_CONF_INLIER_RTO_HSLOPE,
      0, 256);
  CHECK_BOUNDARY(
      ret, meta.prot.memm_e1.MEMM_INL_VAR_PARAM1.bits.MEMM_INL_VAR_X0, 0, 128);
  CHECK_BOUNDARY(
      ret, meta.prot.memm_e1.MEMM_INL_VAR_PARAM1.bits.MEMM_INL_VAR_Y0, 0, 256);
  CHECK_BOUNDARY(ret,
                 meta.prot.memm_e1.MEMM_INL_VAR_PARAM2.bits.MEMM_INL_VAR_SLOPE,
                 0, 256);

  return ret;
}

int32_t CheckTuningImgsysMEReg(const mtk_img_uapi_meta_raw_stats_cfg& meta) {
  int32_t ret = 0;

  CHECK_BOUNDARY(ret, meta.prot.me_e1_param.me_slk_en, 0, 1);
  CHECK_BOUNDARY(ret, meta.prot.me_e1_param.me_fnl_mv_flt_en, 0, 1);
  CHECK_BOUNDARY(ret, meta.prot.me_e1.ME_INK_MV_1.bits.ME_INK_MVX_THLZ, 1, 255);
  CHECK_BOUNDARY(ret, meta.prot.me_e1.ME_INK_MV_1.bits.ME_INK_MVX_THLE, 1, 255);
  CHECK_BOUNDARY(ret, meta.prot.me_e1.ME_INK_MV_1.bits.ME_INK_MVY_THLZ, 1, 63);
  CHECK_BOUNDARY(ret, meta.prot.me_e1.ME_INK_MV_1.bits.ME_INK_MVY_THLE, 1, 63);
  CHECK_BOUNDARY(
      ret, meta.prot.me_e1.ME_ME_LUMA_CMPS_CTRL.bits.ME_LUMA_CMPS_FUNC, 0, 2);
  CHECK_BOUNDARY(
      ret, meta.prot.me_e1.ME_ME_CURR_BLK_CTRL_1.bits.ME_MV_CAND_NUM_UP, 2, 15);
  CHECK_BOUNDARY(ret,
                 meta.prot.me_e1.ME_ME_L0_RAND_HORZ_LUT_1.bits.ME_L0_RNDTBL_H1,
                 1, 63);
  CHECK_BOUNDARY(ret,
                 meta.prot.me_e1.ME_ME_L0_RAND_HORZ_LUT_1.bits.ME_L0_RNDTBL_H2,
                 1, 63);
  CHECK_BOUNDARY(ret,
                 meta.prot.me_e1.ME_ME_L0_RAND_HORZ_LUT_1.bits.ME_L0_RNDTBL_H3,
                 1, 63);
  CHECK_BOUNDARY(ret,
                 meta.prot.me_e1.ME_ME_L0_RAND_HORZ_LUT_1.bits.ME_L0_RNDTBL_H4,
                 1, 63);
  CHECK_BOUNDARY(ret,
                 meta.prot.me_e1.ME_ME_L0_RAND_HORZ_LUT_2.bits.ME_L0_RNDTBL_H5,
                 1, 63);
  CHECK_BOUNDARY(ret,
                 meta.prot.me_e1.ME_ME_L0_RAND_VERT_LUT_1.bits.ME_L0_RNDTBL_V1,
                 1, 63);
  CHECK_BOUNDARY(ret,
                 meta.prot.me_e1.ME_ME_L0_RAND_VERT_LUT_1.bits.ME_L0_RNDTBL_V2,
                 1, 63);
  CHECK_BOUNDARY(ret,
                 meta.prot.me_e1.ME_ME_L0_RAND_VERT_LUT_1.bits.ME_L0_RNDTBL_V3,
                 1, 63);
  CHECK_BOUNDARY(ret,
                 meta.prot.me_e1.ME_ME_L0_RAND_VERT_LUT_1.bits.ME_L0_RNDTBL_V4,
                 1, 63);
  CHECK_BOUNDARY(ret,
                 meta.prot.me_e1.ME_ME_L0_RAND_VERT_LUT_2.bits.ME_L0_RNDTBL_V5,
                 1, 63);
  CHECK_BOUNDARY_SIGN(ret, 16,
                      meta.prot.me_e1.ME_ME_L0_HARRIS_TO_CORNER_LEVEL_CTRL1.bits
                          .ME_L0_HARRIS2CORNER_LV7_TH,
                      -32768, 0);
  CHECK_BOUNDARY_SIGN(ret, 16,
                      meta.prot.me_e1.ME_ME_L0_HARRIS_TO_CORNER_LEVEL_CTRL1.bits
                          .ME_L0_HARRIS2CORNER_LV6_TH,
                      -32768, 0);
  CHECK_BOUNDARY_SIGN(ret, 16,
                      meta.prot.me_e1.ME_ME_L0_HARRIS_TO_CORNER_LEVEL_CTRL2.bits
                          .ME_L0_HARRIS2CORNER_LV5_TH,
                      -32768, 0);
  CHECK_BOUNDARY_SIGN(ret, 16,
                      meta.prot.me_e1.ME_ME_L0_HARRIS_TO_CORNER_LEVEL_CTRL2.bits
                          .ME_L0_HARRIS2CORNER_LV4_TH,
                      -32768, 0);
  CHECK_BOUNDARY_SIGN(ret, 16,
                      meta.prot.me_e1.ME_ME_L0_HARRIS_TO_CORNER_LEVEL_CTRL3.bits
                          .ME_L0_HARRIS2CORNER_LV3_TH,
                      -32768, 0);
  CHECK_BOUNDARY_SIGN(ret, 16,
                      meta.prot.me_e1.ME_ME_L0_HARRIS_TO_CORNER_LEVEL_CTRL3.bits
                          .ME_L0_HARRIS2CORNER_LV2_TH,
                      -32768, 0);
  CHECK_BOUNDARY_SIGN(ret, 16,
                      meta.prot.me_e1.ME_ME_L0_HARRIS_TO_CORNER_LEVEL_CTRL4.bits
                          .ME_L0_HARRIS2CORNER_LV1_TH,
                      -32768, 0);
  CHECK_BOUNDARY_SIGN(ret, 16,
                      meta.prot.me_e1.ME_ME_L0_HARRIS_TO_CORNER_LEVEL_CTRL5.bits
                          .ME_L0_HARRIS2CORNER_EDGE_LV2_TH,
                      0, 32767);
  CHECK_BOUNDARY_SIGN(ret, 16,
                      meta.prot.me_e1.ME_ME_L0_HARRIS_TO_CORNER_LEVEL_CTRL6.bits
                          .ME_L0_HARRIS2CORNER_EDGE_LV1_TH,
                      0, 32767);
  CHECK_BOUNDARY(ret,
                 meta.prot.me_e1.ME_ME_L1_RAND_HORZ_LUT_1.bits.ME_L1_RNDTBL_H1,
                 1, 63);
  CHECK_BOUNDARY(ret,
                 meta.prot.me_e1.ME_ME_L1_RAND_HORZ_LUT_1.bits.ME_L1_RNDTBL_H2,
                 1, 63);
  CHECK_BOUNDARY(ret,
                 meta.prot.me_e1.ME_ME_L1_RAND_HORZ_LUT_1.bits.ME_L1_RNDTBL_H3,
                 1, 63);
  CHECK_BOUNDARY(ret,
                 meta.prot.me_e1.ME_ME_L1_RAND_HORZ_LUT_1.bits.ME_L1_RNDTBL_H4,
                 1, 63);
  CHECK_BOUNDARY(ret,
                 meta.prot.me_e1.ME_ME_L1_RAND_HORZ_LUT_2.bits.ME_L1_RNDTBL_H5,
                 1, 63);
  CHECK_BOUNDARY(ret,
                 meta.prot.me_e1.ME_ME_L1_RAND_VERT_LUT_1.bits.ME_L1_RNDTBL_V1,
                 1, 63);
  CHECK_BOUNDARY(ret,
                 meta.prot.me_e1.ME_ME_L1_RAND_VERT_LUT_1.bits.ME_L1_RNDTBL_V2,
                 1, 63);
  CHECK_BOUNDARY(ret,
                 meta.prot.me_e1.ME_ME_L1_RAND_VERT_LUT_1.bits.ME_L1_RNDTBL_V3,
                 1, 63);
  CHECK_BOUNDARY(ret,
                 meta.prot.me_e1.ME_ME_L1_RAND_VERT_LUT_1.bits.ME_L1_RNDTBL_V4,
                 1, 63);
  CHECK_BOUNDARY(ret,
                 meta.prot.me_e1.ME_ME_L1_RAND_VERT_LUT_2.bits.ME_L1_RNDTBL_V5,
                 1, 63);
  CHECK_BOUNDARY_SIGN(ret, 16,
                      meta.prot.me_e1.ME_ME_L1_HARRIS_TO_CORNER_LEVEL_CTRL1.bits
                          .ME_L1_HARRIS2CORNER_LV7_TH,
                      -32768, 0);
  CHECK_BOUNDARY_SIGN(ret, 16,
                      meta.prot.me_e1.ME_ME_L1_HARRIS_TO_CORNER_LEVEL_CTRL1.bits
                          .ME_L1_HARRIS2CORNER_LV6_TH,
                      -32768, 0);
  CHECK_BOUNDARY_SIGN(ret, 16,
                      meta.prot.me_e1.ME_ME_L1_HARRIS_TO_CORNER_LEVEL_CTRL2.bits
                          .ME_L1_HARRIS2CORNER_LV5_TH,
                      -32768, 0);
  CHECK_BOUNDARY_SIGN(ret, 16,
                      meta.prot.me_e1.ME_ME_L1_HARRIS_TO_CORNER_LEVEL_CTRL2.bits
                          .ME_L1_HARRIS2CORNER_LV4_TH,
                      -32768, 0);
  CHECK_BOUNDARY_SIGN(ret, 16,
                      meta.prot.me_e1.ME_ME_L1_HARRIS_TO_CORNER_LEVEL_CTRL3.bits
                          .ME_L1_HARRIS2CORNER_LV3_TH,
                      -32768, 0);
  CHECK_BOUNDARY_SIGN(ret, 16,
                      meta.prot.me_e1.ME_ME_L1_HARRIS_TO_CORNER_LEVEL_CTRL3.bits
                          .ME_L1_HARRIS2CORNER_LV2_TH,
                      -32768, 0);
  CHECK_BOUNDARY_SIGN(ret, 16,
                      meta.prot.me_e1.ME_ME_L1_HARRIS_TO_CORNER_LEVEL_CTRL4.bits
                          .ME_L1_HARRIS2CORNER_LV1_TH,
                      -32768, 0);
  CHECK_BOUNDARY_SIGN(ret, 16,
                      meta.prot.me_e1.ME_ME_L1_HARRIS_TO_CORNER_LEVEL_CTRL5.bits
                          .ME_L1_HARRIS2CORNER_EDGE_LV2_TH,
                      0, 32767);
  CHECK_BOUNDARY_SIGN(ret, 16,
                      meta.prot.me_e1.ME_ME_L1_HARRIS_TO_CORNER_LEVEL_CTRL6.bits
                          .ME_L1_HARRIS2CORNER_EDGE_LV1_TH,
                      0, 32767);
  CHECK_BOUNDARY(
      ret, meta.prot.me_e1.ME_ME_SEARCH_RANGE.bits.ME_L0_VER_SRCH_RNG, 0, 16);
  CHECK_BOUNDARY(
      ret, meta.prot.me_e1.ME_ME_SEARCH_RANGE.bits.ME_L0_HOR_SRCH_RNG, 0, 64);
  CHECK_BOUNDARY(
      ret, meta.prot.me_e1.ME_ME_SEARCH_RANGE.bits.ME_L1_VER_SRCH_RNG, 0, 4);
  CHECK_BOUNDARY(
      ret, meta.prot.me_e1.ME_ME_SEARCH_RANGE.bits.ME_L1_HOR_SRCH_RNG, 0, 16);
  CHECK_BOUNDARY(
      ret, meta.prot.me_e1.ME_MVP_SEARCH_RANGE.bits.ME_MVP_MMG_VER_SRCH_RNG, 0,
      16);
  CHECK_BOUNDARY(
      ret, meta.prot.me_e1.ME_MVP_SEARCH_RANGE.bits.ME_MVP_MMG_HOR_SRCH_RNG, 0,
      64);
  CHECK_BOUNDARY(ret, meta.prot.me_e1.ME_MV_FIL.bits.ME_MV_BLD_HAR_TH0, 0, 32);
  CHECK_BOUNDARY(ret, meta.prot.me_e1.ME_MV_FIL.bits.ME_MV_BLD_HAR_TH1, 240,
                 255);
  CHECK_BOUNDARY(ret, meta.prot.me_e1.ME_MV_FIL.bits.ME_MV_MIN_MVFLT_WT, 0, 64);
  CHECK_BOUNDARY(
      ret, meta.prot.me_e1.ME_MV_BLD_SLF_WT_0.bits.ME_MV_BLD_SLF_WT_00, 0, 32);
  CHECK_BOUNDARY(
      ret, meta.prot.me_e1.ME_MV_BLD_SLF_WT_0.bits.ME_MV_BLD_SLF_WT_01, 0, 32);
  CHECK_BOUNDARY(
      ret, meta.prot.me_e1.ME_MV_BLD_SLF_WT_0.bits.ME_MV_BLD_SLF_WT_02, 0, 32);
  CHECK_BOUNDARY(
      ret, meta.prot.me_e1.ME_MV_BLD_SLF_WT_0.bits.ME_MV_BLD_SLF_WT_03, 0, 32);
  CHECK_BOUNDARY(
      ret, meta.prot.me_e1.ME_MV_BLD_SLF_WT_1.bits.ME_MV_BLD_SLF_WT_04, 0, 32);
  CHECK_BOUNDARY(
      ret, meta.prot.me_e1.ME_MV_BLD_SLF_WT_1.bits.ME_MV_BLD_SLF_WT_05, 0, 32);
  CHECK_BOUNDARY(
      ret, meta.prot.me_e1.ME_MV_BLD_SLF_WT_1.bits.ME_MV_BLD_SLF_WT_06, 0, 32);
  CHECK_BOUNDARY(
      ret, meta.prot.me_e1.ME_MV_BLD_SLF_WT_1.bits.ME_MV_BLD_SLF_WT_07, 0, 32);
  CHECK_BOUNDARY(
      ret, meta.prot.me_e1.ME_MV_BLD_SLF_WT_2.bits.ME_MV_BLD_SLF_WT_08, 0, 32);
  CHECK_BOUNDARY(ret, meta.prot.me_e1.ME_CONF_MV.bits.ME_CONF_MVIDX_BLD_WEIGHT,
                 0, 256);
  CHECK_BOUNDARY(
      ret,
      meta.prot.me_e1.ME_ME_CURR_BLK_CTRL_4.bits.ME_FORCE_CORNER_LEVEL_VALUE, 0,
      14);
  CHECK_BOUNDARY(
      ret,
      meta.prot.me_e1.ME_ME_CURR_BLK_CTRL_4.bits.ME_FORCE_STILRGN_FCTR_VALUE, 0,
      8);
  CHECK_BOUNDARY(
      ret,
      meta.prot.me_e1.ME_ME_CURR_BLK_COST_CTRL_2.bits.ME_SAD_BLENDING_FORCE_WT,
      0, 8);
  CHECK_BOUNDARY(
      ret,
      meta.prot.me_e1.ME_ME_L0_RAND_PNLTY_CTRL.bits.ME_L0_RND_PENLTY_HARRIS_WT,
      0, 8);
  CHECK_BOUNDARY(ret,
                 meta.prot.me_e1.ME_ME_L0_STILL_STRIP_CTRL_2.bits
                     .ME_L0_STIL_EDGE_NOISE_TOL_RATIO,
                 0, 128);
  CHECK_BOUNDARY(ret,
                 meta.prot.me_e1.ME_ME_L0_STILL_STRIP_CTRL_2.bits
                     .ME_L0_STIL_EDGE_MAX_NOISE_TOL,
                 0, 172);
  CHECK_BOUNDARY(ret,
                 meta.prot.me_e1.ME_ME_L0_STILL_STRIP_CTRL_3.bits
                     .ME_L0_STIL_CUR_HOR_EDGE_RATIO,
                 0, 64);
  CHECK_BOUNDARY(ret,
                 meta.prot.me_e1.ME_ME_L0_STILL_STRIP_CTRL_3.bits
                     .ME_L0_STIL_CUR_VER_EDGE_RATIO,
                 0, 64);
  CHECK_BOUNDARY(
      ret,
      meta.prot.me_e1.ME_ME_L1_RAND_PNLTY_CTRL.bits.ME_L1_RND_PENLTY_HARRIS_WT,
      0, 8);
  CHECK_BOUNDARY(ret,
                 meta.prot.me_e1.ME_ME_L1_STILL_STRIP_CTRL_2.bits
                     .ME_L1_STIL_EDGE_NOISE_TOL_RATIO,
                 0, 128);
  CHECK_BOUNDARY(ret,
                 meta.prot.me_e1.ME_ME_L1_STILL_STRIP_CTRL_2.bits
                     .ME_L1_STIL_EDGE_MAX_NOISE_TOL,
                 0, 172);
  CHECK_BOUNDARY(ret,
                 meta.prot.me_e1.ME_ME_L1_STILL_STRIP_CTRL_3.bits
                     .ME_L1_STIL_CUR_HOR_EDGE_RATIO,
                 0, 64);
  CHECK_BOUNDARY(ret,
                 meta.prot.me_e1.ME_ME_L1_STILL_STRIP_CTRL_3.bits
                     .ME_L1_STIL_CUR_VER_EDGE_RATIO,
                 0, 64);
  CHECK_BOUNDARY(
      ret,
      meta.prot.me_e1.ME_ME_GMM_PARAM2.bits.ME_GMM_TRANSLATION_BLEND_WEIGHT, 0,
      256);
  CHECK_BOUNDARY(ret,
                 meta.prot.me_e1.ME_ME_GMM_PARAM2.bits.ME_GMM_BLENDING_WEIGHT,
                 0, 256);
  CHECK_BOUNDARY(
      ret, meta.prot.me_e1.ME_ME_MMG_LCNF_PARAM0.bits.ME_MMG_LCNF_OUTLIER_VAL,
      0, 256);
  CHECK_BOUNDARY(
      ret, meta.prot.me_e1.ME_ME_MMG_LCNF_PARAM0.bits.ME_MMG_LCNF_FLAT_SCORE, 0,
      256);
  CHECK_BOUNDARY(
      ret,
      meta.prot.me_e1.ME_ME_MMG_LCNF_PARAM1.bits.ME_MMG_LCNF_OUTLIER_SCOREX0, 0,
      256);
  CHECK_BOUNDARY(
      ret,
      meta.prot.me_e1.ME_ME_MMG_LCNF_PARAM2.bits.ME_MMG_LCNF_OUTLIER_SCOREY0, 0,
      256);
  CHECK_BOUNDARY(
      ret,
      meta.prot.me_e1.ME_ME_MMG_LCNF_PARAM3.bits.ME_MMG_LCNF_INLIER_SCOREX0, 0,
      256);
  CHECK_BOUNDARY(
      ret,
      meta.prot.me_e1.ME_ME_MMG_LCNF_PARAM4.bits.ME_MMG_LCNF_INLIER_SCOREY0, 0,
      256);
  CHECK_BOUNDARY(
      ret, meta.prot.me_e1.ME_ME_MMG_LCNF_PARAM5.bits.ME_MMG_LCNF_B_X0, 0, 256);
  CHECK_BOUNDARY_SIGN(
      ret, 10, meta.prot.me_e1.ME_ME_MMG_LCNF_PARAM5.bits.ME_MMG_LCNF_SLOPE_B,
      -256, 256);
  CHECK_BOUNDARY(
      ret, meta.prot.me_e1.ME_ME_MMG_LCNF_PARAM6.bits.ME_MMG_LCNF_B_Y0, 0, 256);
  CHECK_BOUNDARY(ret,
                 meta.prot.me_e1.ME_ME_MMG_LCNF_PARAM7.bits.ME_MMG_LCNF_C2_X0,
                 0, 256);
  CHECK_BOUNDARY(ret,
                 meta.prot.me_e1.ME_ME_MMG_LCNF_PARAM7.bits.ME_MMG_LCNF_C1_X0,
                 0, 256);
  CHECK_BOUNDARY(ret, meta.prot.me_e1.ME_ME_MMG_RST0.bits.ME_MMG_MM_GLB_CONF, 0,
                 256);
  CHECK_BOUNDARY(ret, meta.prot.me_e1.ME_ME_MMG_RST1.bits.ME_MMG_GLB_CONF_THD,
                 0, 256);
  CHECK_BOUNDARY(ret, meta.prot.me_e1.ME_ME_MMG_RST1.bits.ME_MMG_CAND_PNLTY, 0,
                 256);
  CHECK_BOUNDARY(ret,
                 meta.prot.me_e1.ME_ME_MMG_LCNF_PARAM8.bits.ME_MMG_LCNF_C1_Y0,
                 0, 256);
  CHECK_BOUNDARY_SIGN(
      ret, 10, meta.prot.me_e1.ME_ME_MMG_LCNF_PARAM8.bits.ME_MMG_LCNF_SLOPE_C1,
      -256, 256);
  CHECK_BOUNDARY_SIGN(
      ret, 10, meta.prot.me_e1.ME_ME_MMG_LCNF_PARAM9.bits.ME_MMG_LCNF_SLOPE_C2,
      -256, 256);
  CHECK_BOUNDARY(ret,
                 meta.prot.me_e1.ME_ME_MMG_LCNF_PARAM10.bits.ME_MMG_LCNF_C2_Y0,
                 0, 256);
  CHECK_BOUNDARY_SIGN(
      ret, 10, meta.prot.me_e1.ME_ME_MMG_LCNF_PARAM11.bits.ME_MMG_LCNF_SLOPE_D,
      -256, 256);
  CHECK_BOUNDARY_SIGN(
      ret, 10,
      meta.prot.me_e1.ME_ME_MMG_LCNF_PARAM11.bits.ME_MMG_LCNF_SLOPE_CSCORE,
      -256, 256);
  CHECK_BOUNDARY(ret,
                 meta.prot.me_e1.ME_ME_MMG_LCNF_PARAM12.bits.ME_MMG_LCNF_D_Y0,
                 0, 256);
  CHECK_BOUNDARY_SIGN(
      ret, 10,
      meta.prot.me_e1.ME_ME_MMG_LCNF_PARAM13.bits.ME_MMG_LCNF_SLOPE_DSCORE,
      -256, 256);
  CHECK_BOUNDARY(ret,
                 meta.prot.me_e1.ME_ME_MMG_RGN00.bits.ME_MMG_RGN_INLIER_RTO_00,
                 0, 256);
  CHECK_BOUNDARY(ret,
                 meta.prot.me_e1.ME_ME_MMG_RGN00.bits.ME_MMG_RGN_INLIER_RTO_01,
                 0, 256);
  CHECK_BOUNDARY(ret,
                 meta.prot.me_e1.ME_ME_MMG_RGN04.bits.ME_MMG_RGN_INLIER_RTO_02,
                 0, 256);
  CHECK_BOUNDARY(ret,
                 meta.prot.me_e1.ME_ME_MMG_RGN04.bits.ME_MMG_RGN_INLIER_RTO_03,
                 0, 256);
  CHECK_BOUNDARY(ret,
                 meta.prot.me_e1.ME_ME_MMG_RGN08.bits.ME_MMG_RGN_INLIER_RTO_04,
                 0, 256);
  CHECK_BOUNDARY(ret,
                 meta.prot.me_e1.ME_ME_MMG_RGN08.bits.ME_MMG_RGN_INLIER_RTO_05,
                 0, 256);
  CHECK_BOUNDARY(ret,
                 meta.prot.me_e1.ME_ME_MMG_RGN0C.bits.ME_MMG_RGN_INLIER_RTO_06,
                 0, 256);
  CHECK_BOUNDARY(ret,
                 meta.prot.me_e1.ME_ME_MMG_RGN0C.bits.ME_MMG_RGN_INLIER_RTO_07,
                 0, 256);
  CHECK_BOUNDARY(ret,
                 meta.prot.me_e1.ME_ME_MMG_RGN10.bits.ME_MMG_RGN_INLIER_RTO_10,
                 0, 256);
  CHECK_BOUNDARY(ret,
                 meta.prot.me_e1.ME_ME_MMG_RGN10.bits.ME_MMG_RGN_INLIER_RTO_11,
                 0, 256);
  CHECK_BOUNDARY(ret,
                 meta.prot.me_e1.ME_ME_MMG_RGN14.bits.ME_MMG_RGN_INLIER_RTO_12,
                 0, 256);
  CHECK_BOUNDARY(ret,
                 meta.prot.me_e1.ME_ME_MMG_RGN14.bits.ME_MMG_RGN_INLIER_RTO_13,
                 0, 256);
  CHECK_BOUNDARY(ret,
                 meta.prot.me_e1.ME_ME_MMG_RGN18.bits.ME_MMG_RGN_INLIER_RTO_14,
                 0, 256);
  CHECK_BOUNDARY(ret,
                 meta.prot.me_e1.ME_ME_MMG_RGN18.bits.ME_MMG_RGN_INLIER_RTO_15,
                 0, 256);
  CHECK_BOUNDARY(ret,
                 meta.prot.me_e1.ME_ME_MMG_RGN1C.bits.ME_MMG_RGN_INLIER_RTO_16,
                 0, 256);
  CHECK_BOUNDARY(ret,
                 meta.prot.me_e1.ME_ME_MMG_RGN1C.bits.ME_MMG_RGN_INLIER_RTO_17,
                 0, 256);
  CHECK_BOUNDARY(ret,
                 meta.prot.me_e1.ME_ME_MMG_RGN20.bits.ME_MMG_RGN_INLIER_RTO_20,
                 0, 256);
  CHECK_BOUNDARY(ret,
                 meta.prot.me_e1.ME_ME_MMG_RGN20.bits.ME_MMG_RGN_INLIER_RTO_21,
                 0, 256);
  CHECK_BOUNDARY(ret,
                 meta.prot.me_e1.ME_ME_MMG_RGN24.bits.ME_MMG_RGN_INLIER_RTO_22,
                 0, 256);
  CHECK_BOUNDARY(ret,
                 meta.prot.me_e1.ME_ME_MMG_RGN24.bits.ME_MMG_RGN_INLIER_RTO_23,
                 0, 256);
  CHECK_BOUNDARY(ret,
                 meta.prot.me_e1.ME_ME_MMG_RGN28.bits.ME_MMG_RGN_INLIER_RTO_24,
                 0, 256);
  CHECK_BOUNDARY(ret,
                 meta.prot.me_e1.ME_ME_MMG_RGN28.bits.ME_MMG_RGN_INLIER_RTO_25,
                 0, 256);
  CHECK_BOUNDARY(ret,
                 meta.prot.me_e1.ME_ME_MMG_RGN2C.bits.ME_MMG_RGN_INLIER_RTO_26,
                 0, 256);
  CHECK_BOUNDARY(ret,
                 meta.prot.me_e1.ME_ME_MMG_RGN2C.bits.ME_MMG_RGN_INLIER_RTO_27,
                 0, 256);
  CHECK_BOUNDARY(ret,
                 meta.prot.me_e1.ME_ME_MMG_RGN30.bits.ME_MMG_RGN_INLIER_RTO_30,
                 0, 256);
  CHECK_BOUNDARY(ret,
                 meta.prot.me_e1.ME_ME_MMG_RGN30.bits.ME_MMG_RGN_INLIER_RTO_31,
                 0, 256);
  CHECK_BOUNDARY(ret,
                 meta.prot.me_e1.ME_ME_MMG_RGN34.bits.ME_MMG_RGN_INLIER_RTO_32,
                 0, 256);
  CHECK_BOUNDARY(ret,
                 meta.prot.me_e1.ME_ME_MMG_RGN34.bits.ME_MMG_RGN_INLIER_RTO_33,
                 0, 256);
  CHECK_BOUNDARY(ret,
                 meta.prot.me_e1.ME_ME_MMG_RGN38.bits.ME_MMG_RGN_INLIER_RTO_34,
                 0, 256);
  CHECK_BOUNDARY(ret,
                 meta.prot.me_e1.ME_ME_MMG_RGN38.bits.ME_MMG_RGN_INLIER_RTO_35,
                 0, 256);
  CHECK_BOUNDARY(ret,
                 meta.prot.me_e1.ME_ME_MMG_RGN3C.bits.ME_MMG_RGN_INLIER_RTO_36,
                 0, 256);
  CHECK_BOUNDARY(ret,
                 meta.prot.me_e1.ME_ME_MMG_RGN3C.bits.ME_MMG_RGN_INLIER_RTO_37,
                 0, 256);
  CHECK_BOUNDARY(ret,
                 meta.prot.me_e1.ME_ME_MMG_RGN40.bits.ME_MMG_RGN_INLIER_RTO_40,
                 0, 256);
  CHECK_BOUNDARY(ret,
                 meta.prot.me_e1.ME_ME_MMG_RGN40.bits.ME_MMG_RGN_INLIER_RTO_41,
                 0, 256);
  CHECK_BOUNDARY(ret,
                 meta.prot.me_e1.ME_ME_MMG_RGN44.bits.ME_MMG_RGN_INLIER_RTO_42,
                 0, 256);
  CHECK_BOUNDARY(ret,
                 meta.prot.me_e1.ME_ME_MMG_RGN44.bits.ME_MMG_RGN_INLIER_RTO_43,
                 0, 256);
  CHECK_BOUNDARY(ret,
                 meta.prot.me_e1.ME_ME_MMG_RGN48.bits.ME_MMG_RGN_INLIER_RTO_44,
                 0, 256);
  CHECK_BOUNDARY(ret,
                 meta.prot.me_e1.ME_ME_MMG_RGN48.bits.ME_MMG_RGN_INLIER_RTO_45,
                 0, 256);
  CHECK_BOUNDARY(ret,
                 meta.prot.me_e1.ME_ME_MMG_RGN4C.bits.ME_MMG_RGN_INLIER_RTO_46,
                 0, 256);
  CHECK_BOUNDARY(ret,
                 meta.prot.me_e1.ME_ME_MMG_RGN4C.bits.ME_MMG_RGN_INLIER_RTO_47,
                 0, 256);
  CHECK_BOUNDARY(ret,
                 meta.prot.me_e1.ME_ME_MMG_RGN50.bits.ME_MMG_RGN_INLIER_RTO_50,
                 0, 256);
  CHECK_BOUNDARY(ret,
                 meta.prot.me_e1.ME_ME_MMG_RGN50.bits.ME_MMG_RGN_INLIER_RTO_51,
                 0, 256);
  CHECK_BOUNDARY(ret,
                 meta.prot.me_e1.ME_ME_MMG_RGN54.bits.ME_MMG_RGN_INLIER_RTO_52,
                 0, 256);
  CHECK_BOUNDARY(ret,
                 meta.prot.me_e1.ME_ME_MMG_RGN54.bits.ME_MMG_RGN_INLIER_RTO_53,
                 0, 256);
  CHECK_BOUNDARY(ret,
                 meta.prot.me_e1.ME_ME_MMG_RGN58.bits.ME_MMG_RGN_INLIER_RTO_54,
                 0, 256);
  CHECK_BOUNDARY(ret,
                 meta.prot.me_e1.ME_ME_MMG_RGN58.bits.ME_MMG_RGN_INLIER_RTO_55,
                 0, 256);
  CHECK_BOUNDARY(ret,
                 meta.prot.me_e1.ME_ME_MMG_RGN5C.bits.ME_MMG_RGN_INLIER_RTO_56,
                 0, 256);
  CHECK_BOUNDARY(ret,
                 meta.prot.me_e1.ME_ME_MMG_RGN5C.bits.ME_MMG_RGN_INLIER_RTO_57,
                 0, 256);

  return ret;
}

int32_t CheckTuningImgsysRNRReg(const mtk_img_uapi_meta_raw_stats_cfg& meta) {
  int32_t ret = 0;

  // CHECK_BOUNDARY(ret, meta.prot.rnr_t1_param.rnr_slk_gain_0, 0, 255);
  // CHECK_BOUNDARY(ret, meta.prot.rnr_t1_param.rnr_slk_gain_1, 0, 255);

  return ret;
}

int32_t CheckTuningImgsysSNRSReg(const mtk_img_uapi_meta_raw_stats_cfg& meta) {
  int32_t ret = 0;

  CHECK_BOUNDARY(ret, meta.prot.snrs_d1_param.snrs_enc, 0, 1);
  CHECK_BOUNDARY(ret, meta.prot.snrs_d1_param.snrs_eny, 0, 1);
  CHECK_BOUNDARY(ret, meta.prot.snrs_d1_param.snrs_y_flt_idx, 0, 4);
  CHECK_BOUNDARY(ret, meta.prot.snrs_d1_param.snrs_c_flt_idx, 0, 1);
  CHECK_BOUNDARY(ret, meta.prot.snrs_d1_param.snrs_slk_link, 0, 1);
  CHECK_BOUNDARY(ret, meta.prot.snrs_d1_param.snrs_tbl_base_std, 0, 1023);
  CHECK_BOUNDARY(ret, meta.prot.snrs_d1_param.snrs_table_en, 0, 1);
  CHECK_BOUNDARY(ret, meta.prot.snrs_d1_param.snrs_tbl_prc, 0, 1);
  CHECK_BOUNDARY(ret, meta.prot.snrs_d1.SNRS_CON1.bits.SNRS_Y_FLT_IDX, 0, 4);
  CHECK_BOUNDARY(ret, meta.prot.snrs_d1.SNRS_SM_EDGE.bits.SNRS_C_SM_EDGE_STR, 0,
                 4);
  CHECK_BOUNDARY(ret, meta.prot.snrs_d1.SNRS_SM_EDGE.bits.SNRS_Y_SM_EDGE_SL, 0,
                 8);
  CHECK_BOUNDARY(ret, meta.prot.snrs_d1.SNRS_YAD1.bits.SNRS_CEN_GAIN_LO_TH, 0,
                 16);
  CHECK_BOUNDARY(ret, meta.prot.snrs_d1.SNRS_YAD1.bits.SNRS_CEN_GAIN_HI_TH, 0,
                 16);
  CHECK_BOUNDARY(ret, meta.prot.snrs_d1.SNRS_Y4LUT3.bits.SNRS_Y_SCALE_CPY0, 0,
                 16);
  CHECK_BOUNDARY(ret, meta.prot.snrs_d1.SNRS_Y4LUT3.bits.SNRS_Y_SCALE_CPY1, 0,
                 16);
  CHECK_BOUNDARY(ret, meta.prot.snrs_d1.SNRS_Y4LUT3.bits.SNRS_Y_SCALE_CPY2, 0,
                 16);
  CHECK_BOUNDARY(ret, meta.prot.snrs_d1.SNRS_Y4LUT3.bits.SNRS_Y_SCALE_CPY3, 0,
                 16);
  CHECK_BOUNDARY(ret, meta.prot.snrs_d1.SNRS_Y4LUT4.bits.SNRS_Y_SCALE_CPY4, 0,
                 16);
  CHECK_BOUNDARY(ret, meta.prot.snrs_d1.SNRS_Y4LUT4.bits.SNRS_Y_SCALE_CPY5, 0,
                 16);
  CHECK_BOUNDARY(ret, meta.prot.snrs_d1.SNRS_Y4LUT4.bits.SNRS_Y_SCALE_CPY6, 0,
                 16);
  CHECK_BOUNDARY(ret, meta.prot.snrs_d1.SNRS_Y4LUT4.bits.SNRS_Y_SCALE_CPY7, 0,
                 16);
  CHECK_BOUNDARY(ret, meta.prot.snrs_d1.SNRS_Y4LUT5.bits.SNRS_Y_SCALE_CPY8, 0,
                 16);
  CHECK_BOUNDARY_SIGN(
      ret, 5, meta.prot.snrs_d1.SNRS_Y4LUT5.bits.SNRS_Y_SCALE_SP0, -15, 15);
  CHECK_BOUNDARY_SIGN(
      ret, 5, meta.prot.snrs_d1.SNRS_Y4LUT5.bits.SNRS_Y_SCALE_SP1, -15, 15);
  CHECK_BOUNDARY_SIGN(
      ret, 5, meta.prot.snrs_d1.SNRS_Y4LUT5.bits.SNRS_Y_SCALE_SP2, -15, 15);
  CHECK_BOUNDARY_SIGN(
      ret, 5, meta.prot.snrs_d1.SNRS_Y4LUT6.bits.SNRS_Y_SCALE_SP3, -15, 15);
  CHECK_BOUNDARY_SIGN(
      ret, 5, meta.prot.snrs_d1.SNRS_Y4LUT6.bits.SNRS_Y_SCALE_SP4, -15, 15);
  CHECK_BOUNDARY_SIGN(
      ret, 5, meta.prot.snrs_d1.SNRS_Y4LUT6.bits.SNRS_Y_SCALE_SP5, -15, 15);
  CHECK_BOUNDARY_SIGN(
      ret, 5, meta.prot.snrs_d1.SNRS_Y4LUT6.bits.SNRS_Y_SCALE_SP6, -15, 15);
  CHECK_BOUNDARY_SIGN(
      ret, 5, meta.prot.snrs_d1.SNRS_Y4LUT7.bits.SNRS_Y_SCALE_SP7, -15, 15);
  CHECK_BOUNDARY_SIGN(
      ret, 5, meta.prot.snrs_d1.SNRS_Y4LUT7.bits.SNRS_Y_SCALE_SP8, -15, 15);
  CHECK_BOUNDARY(ret, meta.prot.snrs_d1.SNRS_ACT2.bits.SNRS_Y_ACT_CEN_OFT, 0,
                 32);
  CHECK_BOUNDARY(ret, meta.prot.snrs_d1.SNRS_ACT2.bits.SNRS_Y_ACT_CEN_TH, 0,
                 32);
  CHECK_BOUNDARY(ret, meta.prot.snrs_d1.SNRS_YLVL0.bits.SNRS_Y_L1_RNG_RAT_SL, 0,
                 5);
  CHECK_BOUNDARY(ret, meta.prot.snrs_d1.SNRS_HF_COR.bits.SNRS_Y_HF_BAL_MODE, 0,
                 2);
  CHECK_BOUNDARY(ret, meta.prot.snrs_d1.SNRS_HF_COR.bits.SNRS_Y_HF_BAL_STR, 0,
                 32);
  CHECK_BOUNDARY_SIGN(
      ret, 6, meta.prot.snrs_d1.SNRS_HF_ACT4.bits.SNRS_Y_HF_ACT_SP3, -31, 31);
  CHECK_BOUNDARY_SIGN(
      ret, 6, meta.prot.snrs_d1.SNRS_HF_ACT4.bits.SNRS_Y_HF_ACT_SP4, -31, 31);
  CHECK_BOUNDARY(ret, meta.prot.snrs_d1.SNRS_HF_ACT3.bits.SNRS_Y_HF_ACT_Y4, 0,
                 64);
  CHECK_BOUNDARY_SIGN(
      ret, 6, meta.prot.snrs_d1.SNRS_HF_ACT3.bits.SNRS_Y_HF_ACT_SP0, -31, 31);
  CHECK_BOUNDARY_SIGN(
      ret, 6, meta.prot.snrs_d1.SNRS_HF_ACT3.bits.SNRS_Y_HF_ACT_SP1, -31, 31);
  CHECK_BOUNDARY_SIGN(
      ret, 6, meta.prot.snrs_d1.SNRS_HF_ACT3.bits.SNRS_Y_HF_ACT_SP2, -31, 31);
  CHECK_BOUNDARY(ret, meta.prot.snrs_d1.SNRS_HF_ACT2.bits.SNRS_Y_HF_ACT_Y0, 0,
                 64);
  CHECK_BOUNDARY(ret, meta.prot.snrs_d1.SNRS_HF_ACT2.bits.SNRS_Y_HF_ACT_Y1, 0,
                 64);
  CHECK_BOUNDARY(ret, meta.prot.snrs_d1.SNRS_HF_ACT2.bits.SNRS_Y_HF_ACT_Y2, 0,
                 64);
  CHECK_BOUNDARY(ret, meta.prot.snrs_d1.SNRS_HF_ACT2.bits.SNRS_Y_HF_ACT_Y3, 0,
                 64);
  CHECK_BOUNDARY_SIGN(
      ret, 6, meta.prot.snrs_d1.SNRS_HF_LUMA4.bits.SNRS_Y_HF_LUMA_SP3, -31, 31);
  CHECK_BOUNDARY_SIGN(
      ret, 6, meta.prot.snrs_d1.SNRS_HF_LUMA4.bits.SNRS_Y_HF_LUMA_SP4, -31, 31);
  CHECK_BOUNDARY(ret, meta.prot.snrs_d1.SNRS_HF_LUMA3.bits.SNRS_Y_HF_LUMA_Y4, 0,
                 64);
  CHECK_BOUNDARY_SIGN(
      ret, 6, meta.prot.snrs_d1.SNRS_HF_LUMA3.bits.SNRS_Y_HF_LUMA_SP0, -31, 31);
  CHECK_BOUNDARY_SIGN(
      ret, 6, meta.prot.snrs_d1.SNRS_HF_LUMA3.bits.SNRS_Y_HF_LUMA_SP1, -31, 31);
  CHECK_BOUNDARY_SIGN(
      ret, 6, meta.prot.snrs_d1.SNRS_HF_LUMA3.bits.SNRS_Y_HF_LUMA_SP2, -31, 31);
  CHECK_BOUNDARY(ret, meta.prot.snrs_d1.SNRS_HF_LUMA2.bits.SNRS_Y_HF_LUMA_Y0, 0,
                 64);
  CHECK_BOUNDARY(ret, meta.prot.snrs_d1.SNRS_HF_LUMA2.bits.SNRS_Y_HF_LUMA_Y1, 0,
                 64);
  CHECK_BOUNDARY(ret, meta.prot.snrs_d1.SNRS_HF_LUMA2.bits.SNRS_Y_HF_LUMA_Y2, 0,
                 64);
  CHECK_BOUNDARY(ret, meta.prot.snrs_d1.SNRS_HF_LUMA2.bits.SNRS_Y_HF_LUMA_Y3, 0,
                 64);
  CHECK_BOUNDARY(ret, meta.prot.snrs_d1.SNRS_ACTC.bits.SNRS_C_BLD, 0, 64);

  return ret;
}

int32_t CheckTuningImgsysSNRReg(const mtk_img_uapi_meta_raw_stats_cfg& meta) {
  int32_t ret = 0;

  CHECK_BOUNDARY(ret, meta.prot.snr_d1_param.snr_enc, 0, 1);
  CHECK_BOUNDARY(ret, meta.prot.snr_d1_param.snr_eny, 0, 1);
  CHECK_BOUNDARY(ret, meta.prot.snr_d1_param.snr_y_flt1_idx, 0, 1);
  CHECK_BOUNDARY(ret, meta.prot.snr_d1_param.snr_y_flt2_idx, 0, 2);
  CHECK_BOUNDARY(ret, meta.prot.snr_d1_param.snr_y_flt3_idx, 0, 4);
  CHECK_BOUNDARY(ret, meta.prot.snr_d1_param.snr_c_flt_idx, 0, 1);
  CHECK_BOUNDARY(ret, meta.prot.snr_d1_param.snr_y_l3_off, 0, 1);
  CHECK_BOUNDARY(ret, meta.prot.snr_d1_param.snr_tnr_link, 0, 1);
  CHECK_BOUNDARY(ret, meta.prot.snr_d1_param.snr_slk_link, 0, 1);
  CHECK_BOUNDARY(ret, meta.prot.snr_d1_param.snr_act_link, 0, 1);
  CHECK_BOUNDARY(ret, meta.prot.snr_d1_param.snr_y_pflt_idx, 0, 2);
  CHECK_BOUNDARY(ret, meta.prot.snr_d1_param.snr_tbl_base_std, 0, 1023);
  CHECK_BOUNDARY(ret, meta.prot.snr_d1_param.snr_table_en, 0, 1);
  CHECK_BOUNDARY(ret, meta.prot.snr_d1_param.snr_tbl_prc, 0, 1);
  CHECK_BOUNDARY(ret, meta.prot.snr_d1.SNR_CON1.bits.SNR_Y_FLT2_IDX, 0, 2);
  CHECK_BOUNDARY(ret, meta.prot.snr_d1.SNR_CON1.bits.SNR_Y_FLT3_IDX, 0, 4);
  CHECK_BOUNDARY(ret, meta.prot.snr_d1.SNR_CON1.bits.SNR_Y_PFLT_IDX, 0, 2);
  CHECK_BOUNDARY(ret, meta.prot.snr_d1.SNR_SM_EDGE.bits.SNR_C_SM_EDGE_STR, 0,
                 4);
  CHECK_BOUNDARY(ret, meta.prot.snr_d1.SNR_SM_EDGE.bits.SNR_Y_SM_EDGE_SL, 0, 8);
  CHECK_BOUNDARY(ret, meta.prot.snr_d1.SNR_YAD1.bits.SNR_CEN_GAIN_LO_TH, 0, 16);
  CHECK_BOUNDARY(ret, meta.prot.snr_d1.SNR_YAD1.bits.SNR_CEN_GAIN_HI_TH, 0, 16);
  CHECK_BOUNDARY(ret, meta.prot.snr_d1.SNR_YAD1.bits.SNR_CEN_GAIN_LO_TH_LPF, 0,
                 16);
  CHECK_BOUNDARY(ret, meta.prot.snr_d1.SNR_YAD1.bits.SNR_CEN_GAIN_HI_TH_LPF, 0,
                 16);
  CHECK_BOUNDARY(ret, meta.prot.snr_d1.SNR_Y4LUT3.bits.SNR_Y_SCALE_CPY0, 0, 16);
  CHECK_BOUNDARY(ret, meta.prot.snr_d1.SNR_Y4LUT3.bits.SNR_Y_SCALE_CPY1, 0, 16);
  CHECK_BOUNDARY(ret, meta.prot.snr_d1.SNR_Y4LUT3.bits.SNR_Y_SCALE_CPY2, 0, 16);
  CHECK_BOUNDARY(ret, meta.prot.snr_d1.SNR_Y4LUT3.bits.SNR_Y_SCALE_CPY3, 0, 16);
  CHECK_BOUNDARY(ret, meta.prot.snr_d1.SNR_Y4LUT4.bits.SNR_Y_SCALE_CPY4, 0, 16);
  CHECK_BOUNDARY(ret, meta.prot.snr_d1.SNR_Y4LUT4.bits.SNR_Y_SCALE_CPY5, 0, 16);
  CHECK_BOUNDARY(ret, meta.prot.snr_d1.SNR_Y4LUT4.bits.SNR_Y_SCALE_CPY6, 0, 16);
  CHECK_BOUNDARY(ret, meta.prot.snr_d1.SNR_Y4LUT4.bits.SNR_Y_SCALE_CPY7, 0, 16);
  CHECK_BOUNDARY(ret, meta.prot.snr_d1.SNR_Y4LUT5.bits.SNR_Y_SCALE_CPY8, 0, 16);
  CHECK_BOUNDARY_SIGN(ret, 5, meta.prot.snr_d1.SNR_Y4LUT5.bits.SNR_Y_SCALE_SP0,
                      -15, 15);
  CHECK_BOUNDARY_SIGN(ret, 5, meta.prot.snr_d1.SNR_Y4LUT5.bits.SNR_Y_SCALE_SP1,
                      -15, 15);
  CHECK_BOUNDARY_SIGN(ret, 5, meta.prot.snr_d1.SNR_Y4LUT5.bits.SNR_Y_SCALE_SP2,
                      -15, 15);
  CHECK_BOUNDARY_SIGN(ret, 5, meta.prot.snr_d1.SNR_Y4LUT6.bits.SNR_Y_SCALE_SP3,
                      -15, 15);
  CHECK_BOUNDARY_SIGN(ret, 5, meta.prot.snr_d1.SNR_Y4LUT6.bits.SNR_Y_SCALE_SP4,
                      -15, 15);
  CHECK_BOUNDARY_SIGN(ret, 5, meta.prot.snr_d1.SNR_Y4LUT6.bits.SNR_Y_SCALE_SP5,
                      -15, 15);
  CHECK_BOUNDARY_SIGN(ret, 5, meta.prot.snr_d1.SNR_Y4LUT6.bits.SNR_Y_SCALE_SP6,
                      -15, 15);
  CHECK_BOUNDARY_SIGN(ret, 5, meta.prot.snr_d1.SNR_Y4LUT7.bits.SNR_Y_SCALE_SP7,
                      -15, 15);
  CHECK_BOUNDARY_SIGN(ret, 5, meta.prot.snr_d1.SNR_Y4LUT7.bits.SNR_Y_SCALE_SP8,
                      -15, 15);
  CHECK_BOUNDARY(ret, meta.prot.snr_d1.SNR_ACT1.bits.SNR_Y_ACT_BLD, 0, 32);
  CHECK_BOUNDARY(ret, meta.prot.snr_d1.SNR_ACT2.bits.SNR_Y_ACT_CEN_OFT, 0, 32);
  CHECK_BOUNDARY(ret, meta.prot.snr_d1.SNR_ACT2.bits.SNR_Y_ACT_CEN_TH, 0, 32);
  CHECK_BOUNDARY(ret, meta.prot.snr_d1.SNR_YLVL0.bits.SNR_Y_L1_RNG_RAT_SL, 0,
                 5);
  CHECK_BOUNDARY(ret, meta.prot.snr_d1.SNR_YLVL0.bits.SNR_Y_L2_RNG_RAT_SL, 0,
                 5);
  CHECK_BOUNDARY(ret, meta.prot.snr_d1.SNR_YLVL0.bits.SNR_Y_L3_RNG_RAT_SL, 0,
                 5);
  CHECK_BOUNDARY(ret, meta.prot.snr_d1.SNR_HF_COR.bits.SNR_C_HF_BAL_STR, 0, 32);
  CHECK_BOUNDARY(ret, meta.prot.snr_d1.SNR_HF_COR.bits.SNR_Y_HF_BAL_MODE, 0, 2);
  CHECK_BOUNDARY(ret, meta.prot.snr_d1.SNR_HF_COR.bits.SNR_Y_HF_BAL_STR, 0, 32);
  CHECK_BOUNDARY_SIGN(
      ret, 6, meta.prot.snr_d1.SNR_HF_ACT4.bits.SNR_Y_HF_ACT_SP3, -31, 31);
  CHECK_BOUNDARY_SIGN(
      ret, 6, meta.prot.snr_d1.SNR_HF_ACT4.bits.SNR_Y_HF_ACT_SP4, -31, 31);
  CHECK_BOUNDARY(ret, meta.prot.snr_d1.SNR_HF_ACT3.bits.SNR_Y_HF_ACT_Y4, 0, 64);
  CHECK_BOUNDARY_SIGN(
      ret, 6, meta.prot.snr_d1.SNR_HF_ACT3.bits.SNR_Y_HF_ACT_SP0, -31, 31);
  CHECK_BOUNDARY_SIGN(
      ret, 6, meta.prot.snr_d1.SNR_HF_ACT3.bits.SNR_Y_HF_ACT_SP1, -31, 31);
  CHECK_BOUNDARY_SIGN(
      ret, 6, meta.prot.snr_d1.SNR_HF_ACT3.bits.SNR_Y_HF_ACT_SP2, -31, 31);
  CHECK_BOUNDARY(ret, meta.prot.snr_d1.SNR_HF_ACT2.bits.SNR_Y_HF_ACT_Y0, 0, 64);
  CHECK_BOUNDARY(ret, meta.prot.snr_d1.SNR_HF_ACT2.bits.SNR_Y_HF_ACT_Y1, 0, 64);
  CHECK_BOUNDARY(ret, meta.prot.snr_d1.SNR_HF_ACT2.bits.SNR_Y_HF_ACT_Y2, 0, 64);
  CHECK_BOUNDARY(ret, meta.prot.snr_d1.SNR_HF_ACT2.bits.SNR_Y_HF_ACT_Y3, 0, 64);
  CHECK_BOUNDARY_SIGN(
      ret, 6, meta.prot.snr_d1.SNR_HF_LUMA4.bits.SNR_Y_HF_LUMA_SP3, -31, 31);
  CHECK_BOUNDARY_SIGN(
      ret, 6, meta.prot.snr_d1.SNR_HF_LUMA4.bits.SNR_Y_HF_LUMA_SP4, -31, 31);
  CHECK_BOUNDARY(ret, meta.prot.snr_d1.SNR_HF_LUMA3.bits.SNR_Y_HF_LUMA_Y4, 0,
                 64);
  CHECK_BOUNDARY_SIGN(
      ret, 6, meta.prot.snr_d1.SNR_HF_LUMA3.bits.SNR_Y_HF_LUMA_SP0, -31, 31);
  CHECK_BOUNDARY_SIGN(
      ret, 6, meta.prot.snr_d1.SNR_HF_LUMA3.bits.SNR_Y_HF_LUMA_SP1, -31, 31);
  CHECK_BOUNDARY_SIGN(
      ret, 6, meta.prot.snr_d1.SNR_HF_LUMA3.bits.SNR_Y_HF_LUMA_SP2, -31, 31);
  CHECK_BOUNDARY(ret, meta.prot.snr_d1.SNR_HF_LUMA2.bits.SNR_Y_HF_LUMA_Y0, 0,
                 64);
  CHECK_BOUNDARY(ret, meta.prot.snr_d1.SNR_HF_LUMA2.bits.SNR_Y_HF_LUMA_Y1, 0,
                 64);
  CHECK_BOUNDARY(ret, meta.prot.snr_d1.SNR_HF_LUMA2.bits.SNR_Y_HF_LUMA_Y2, 0,
                 64);
  CHECK_BOUNDARY(ret, meta.prot.snr_d1.SNR_HF_LUMA2.bits.SNR_Y_HF_LUMA_Y3, 0,
                 64);
  CHECK_BOUNDARY(ret, meta.prot.snr_d1.SNR_ACTC.bits.SNR_C_BLD, 0, 64);
  CHECK_BOUNDARY(ret, meta.prot.snr_d1.SNR_TNR_GAIN6.bits.SNR_TNR_CEN_GAIN, 0,
                 16);
  CHECK_BOUNDARY(ret, meta.prot.snr_d1.SNR_CNT_CON.bits.SNR_CNT_UV_GAIN2, 0,
                 64);
  CHECK_BOUNDARY(ret, meta.prot.snr_d1.SNR_CNT_UVLUT.bits.SNR_CNT_UV_GAIN1, 0,
                 64);
  CHECK_BOUNDARY(ret, meta.prot.snr_d1.SNR_CNT_HUE1.bits.SNR_CNT_HUE_X1, 0,
                 359);
  CHECK_BOUNDARY(ret, meta.prot.snr_d1.SNR_CNT_HUE1.bits.SNR_CNT_HUE_X2, 0,
                 359);
  CHECK_BOUNDARY(ret, meta.prot.snr_d1.SNR_CNT_HUE2.bits.SNR_CNT_HUE_X3, 0,
                 359);
  CHECK_BOUNDARY(ret, meta.prot.snr_d1.SNR_CNT_HUE2.bits.SNR_CNT_HUE_X4, 0,
                 359);
  CHECK_BOUNDARY(ret, meta.prot.snr_d1.SNR_CNT_HUE3.bits.SNR_CNT_HUE_GAIN1, 0,
                 64);
  CHECK_BOUNDARY(ret, meta.prot.snr_d1.SNR_CNT_HUE3.bits.SNR_CNT_HUE_GAIN2, 0,
                 64);

  return ret;
}

int32_t CheckTuningImgsysTDSHPReg(const mtk_img_uapi_meta_raw_stats_cfg& meta) {
  int32_t ret = 0;

  CHECK_BOUNDARY(ret, meta.prot.tdshp_p1a_param.tdshp_tdshp_softcoring_gain, 0,
                 255);
  CHECK_BOUNDARY(ret, meta.prot.tdshp_p1a_param.tdshp_tdshp_gain_high, 0, 255);
  CHECK_BOUNDARY(ret, meta.prot.tdshp_p1a_param.tdshp_tdshp_gain_mid, 0, 255);
  CHECK_BOUNDARY(ret, meta.prot.tdshp_p1a_param.tdshp_tdshp_en, 0, 1);
  CHECK_BOUNDARY(ret, meta.prot.tdshp_p1a_param.tdshp_tdshp_ctrl_en, 0, 1);
  CHECK_BOUNDARY(ret, meta.prot.tdshp_p1a_param.tdshp_tdshp_reset, 0, 1);
  CHECK_BOUNDARY(ret, meta.prot.tdshp_p1b_param.tdshp_tdshp_softcoring_gain, 0,
                 255);
  CHECK_BOUNDARY(ret, meta.prot.tdshp_p1b_param.tdshp_tdshp_gain_high, 0, 255);
  CHECK_BOUNDARY(ret, meta.prot.tdshp_p1b_param.tdshp_tdshp_gain_mid, 0, 255);
  CHECK_BOUNDARY(ret, meta.prot.tdshp_p1b_param.tdshp_tdshp_en, 0, 1);
  CHECK_BOUNDARY(ret, meta.prot.tdshp_p1b_param.tdshp_tdshp_ctrl_en, 0, 1);
  CHECK_BOUNDARY(ret, meta.prot.tdshp_p1b_param.tdshp_tdshp_reset, 0, 1);
  CHECK_BOUNDARY(
      ret, meta.prot.tdshp_p1a.TDSHP_TDSHP_TDSHP_03.bits.TDSHP_TDSHP_SAT_PROC,
      0, 32);
  CHECK_BOUNDARY(ret,
                 meta.prot.tdshp_p1a.TDSHP_TDSHP_TDSHP_09.bits
                     .TDSHP_TDSHP_LEVEL_BLENDING_ALPHA,
                 0, 32);
  CHECK_BOUNDARY(ret,
                 meta.prot.tdshp_p1a.TDSHP_TDSHP_POST_YLEV_04.bits
                     .TDSHP_TDSHP_POST_LEVEL_BLENDING_ALPHA,
                 0, 32);
  CHECK_BOUNDARY(
      ret, meta.prot.tdshp_p1b.TDSHP_TDSHP_TDSHP_03.bits.TDSHP_TDSHP_SAT_PROC,
      0, 32);
  CHECK_BOUNDARY(ret,
                 meta.prot.tdshp_p1b.TDSHP_TDSHP_TDSHP_09.bits
                     .TDSHP_TDSHP_LEVEL_BLENDING_ALPHA,
                 0, 32);
  CHECK_BOUNDARY(ret,
                 meta.prot.tdshp_p1b.TDSHP_TDSHP_POST_YLEV_04.bits
                     .TDSHP_TDSHP_POST_LEVEL_BLENDING_ALPHA,
                 0, 32);

  return ret;
}

int32_t CheckTuningImgsysTNCSReg(const mtk_img_uapi_meta_raw_stats_cfg& meta) {
  int32_t ret = 0;

  CHECK_BOUNDARY(ret, meta.prot.tncs_t1_param.tncs_gtms_drzs1n_vert_first, 0,
                 1);
  CHECK_BOUNDARY(ret, meta.prot.tncs_t1_param.tncs_gtms_slm_drzs1n_vert_first,
                 0, 1);
  CHECK_BOUNDARY(ret, meta.prot.tncs_t1_param.tncs_bces_drzs1n_vert_first, 0,
                 1);
  CHECK_BOUNDARY(
      ret, meta.prot.tncs_t1.TNCS_GTMS_HIST.bits.TNCS_GTMS_HIST_X_DOMAIN, 0, 2);
  CHECK_BOUNDARY(
      ret, meta.prot.tncs_t1.TNCS_BCES_HIST.bits.TNCS_BCES_HIST_DOMAIN, 0, 2);
  CHECK_BOUNDARY(
      ret,
      meta.prot.tncs_t1.TNCS_BCES_FLAT_APL_LINE.bits.TNCS_BCES_FLAT_VER_WGT, 0,
      8);
  CHECK_BOUNDARY(ret,
                 meta.prot.tncs_t1.TNCS_BCES_FLAT_APL_LINE.bits
                     .TNCS_BCES_FLAT_VER_LINE_LNGTH_SLP,
                 0, 4096);

  return ret;
}

int32_t CheckTuningImgsysTNCReg(const mtk_img_uapi_meta_raw_stats_cfg& meta) {
  int32_t ret = 0;

  CHECK_BOUNDARY(ret, meta.prot.tnc_d1_param.tnc_c3d_mode_sel, 0, 1);
  CHECK_BOUNDARY(ret, meta.prot.tnc_d1.TNC_BCE_FORMAT.bits.TNC_BCE_CURVE_DOMAIN,
                 0, 2);
  CHECK_BOUNDARY(ret, meta.prot.tnc_d1.TNC_BCE_BLK_NUM.bits.TNC_BCE_BLK_X_NUM,
                 1, 12);
  CHECK_BOUNDARY(ret, meta.prot.tnc_d1.TNC_BCE_BLK_NUM.bits.TNC_BCE_BLK_Y_NUM,
                 1, 9);
  CHECK_BOUNDARY_SIGN(ret, 13,
                      meta.prot.tnc_d1.TNC_C2G_CONV_0B.bits.TNC_C2G_Y_OFST,
                      -1024, 1023);
  CHECK_BOUNDARY_SIGN(
      ret, 12, meta.prot.tnc_d1.TNC_C2G_CONV_1B.bits.TNC_C2G_U_OFST, -512, 511);
  CHECK_BOUNDARY_SIGN(
      ret, 12, meta.prot.tnc_d1.TNC_C2G_CONV_2B.bits.TNC_C2G_V_OFST, -512, 511);
  CHECK_BOUNDARY_SIGN(ret, 15,
                      meta.prot.tnc_d1.TNC_G2C_CONV_0B.bits.TNC_G2C_Y_OFST,
                      -1024, 1023);
  CHECK_BOUNDARY_SIGN(
      ret, 14, meta.prot.tnc_d1.TNC_G2C_CONV_1B.bits.TNC_G2C_U_OFST, -512, 511);
  CHECK_BOUNDARY_SIGN(
      ret, 14, meta.prot.tnc_d1.TNC_G2C_CONV_2B.bits.TNC_G2C_V_OFST, -512, 511);
  CHECK_BOUNDARY(ret, meta.prot.tnc_d1.TNC_HFE_BLD_CPY.bits.TNC_HFE_BLD_CPY3, 0,
                 16);
  CHECK_BOUNDARY(ret, meta.prot.tnc_d1.TNC_HFE_BLD_CPY.bits.TNC_HFE_BLD_CPY2, 0,
                 16);
  CHECK_BOUNDARY(ret, meta.prot.tnc_d1.TNC_HFE_BLD_CPY.bits.TNC_HFE_BLD_CPY1, 0,
                 16);
  CHECK_BOUNDARY(ret, meta.prot.tnc_d1.TNC_HFE_BLD_CPY.bits.TNC_HFE_BLD_CPY0, 0,
                 16);
  CHECK_BOUNDARY(ret, meta.prot.tnc_d1.TNC_HFR_PARA.bits.TNC_HFR_B_NEG, 0, 16);
  CHECK_BOUNDARY(ret, meta.prot.tnc_d1.TNC_HFR_PARA.bits.TNC_HFR_B_POS, 0, 16);
  CHECK_BOUNDARY(ret, meta.prot.tnc_d1.TNC_HFR_PARA.bits.TNC_HFR_A_NEG, 0, 16);
  CHECK_BOUNDARY(ret, meta.prot.tnc_d1.TNC_HFR_PARA.bits.TNC_HFR_A_POS, 0, 16);
  CHECK_BOUNDARY(
      ret, meta.prot.tnc_d1.TNC_HFR_SAT_GAIN_LO_RG.bits.TNC_HFR_SAT_GAIN_LO_G,
      4096, 65535);
  CHECK_BOUNDARY(
      ret, meta.prot.tnc_d1.TNC_HFR_SAT_GAIN_LO_RG.bits.TNC_HFR_SAT_GAIN_LO_R,
      4096, 65535);
  CHECK_BOUNDARY(
      ret, meta.prot.tnc_d1.TNC_HFR_SAT_GAIN_LO_B.bits.TNC_HFR_SAT_GAIN_LO_B,
      4096, 65535);
  CHECK_BOUNDARY(ret, meta.prot.tnc_d1.TNC_GTM_FORMAT.bits.TNC_GTM_CURVE_DOMAIN,
                 0, 2);
  CHECK_BOUNDARY(
      ret, meta.prot.tnc_d1.TNC_LME_DBLD_CPY_A.bits.TNC_LME_DBLD_CPY1, 0, 256);
  CHECK_BOUNDARY(
      ret, meta.prot.tnc_d1.TNC_LME_DBLD_CPY_A.bits.TNC_LME_DBLD_CPY0, 0, 256);
  CHECK_BOUNDARY(
      ret, meta.prot.tnc_d1.TNC_LME_DBLD_CPY_B.bits.TNC_LME_DBLD_CPY3, 0, 256);
  CHECK_BOUNDARY(
      ret, meta.prot.tnc_d1.TNC_LME_DBLD_CPY_B.bits.TNC_LME_DBLD_CPY2, 0, 256);
  CHECK_BOUNDARY(
      ret, meta.prot.tnc_d1.TNC_LME_PARA.bits.TNC_LME_RNG_BLD_TRANS_BIT, 0, 8);
  CHECK_BOUNDARY(ret, meta.prot.tnc_d1.TNC_LME_PARA.bits.TNC_LME_RNG_BLD_TH, 0,
                 256);

  return ret;
}

int32_t CheckTuningImgsysTNRReg(const mtk_img_uapi_meta_raw_stats_cfg& meta) {
  int32_t ret = 0;

  CHECK_BOUNDARY(ret, meta.prot.tnr_param.tnr_fus_ss_en, 0, 1);
  CHECK_BOUNDARY(ret, meta.prot.tnr_param.tnr_fus_mode, 0, 15);
  CHECK_BOUNDARY(ret, meta.prot.tnr_param.tnr_frame_idx, 0, 255);
  CHECK_BOUNDARY(ret, meta.prot.tnr_param.tnr_gf_en, 0, 1);
  CHECK_BOUNDARY(ret, meta.prot.tnr_param.tnr_ds_en, 0, 1);
  CHECK_BOUNDARY(ret, meta.prot.tnr_param.tnr_lc_en, 0, 1);
  CHECK_BOUNDARY(ret, meta.prot.tnr_param.tnr_slk_en, 0, 1);
  CHECK_BOUNDARY(ret, meta.prot.tnr_param.tnr_ab_en, 0, 1);
  CHECK_BOUNDARY(ret, meta.prot.tnr_param.tnr_ra_en, 0, 1);
  CHECK_BOUNDARY(ret, meta.prot.tnr_param.tnr_aimp_mode, 0, 7);
  CHECK_BOUNDARY(ret, meta.prot.tnr_param.tnr_upnr_img_y_bld, 0, 127);
  CHECK_BOUNDARY(ret, meta.prot.tnr_param.tnr_upnr_img_c_bld, 0, 127);
  CHECK_BOUNDARY(
      ret,
      meta.prot.tnr_d1.TNR_GLOBAL_FREQUENCY_STATISTICS0.bits.TNR_GF_SAMPLING, 0,
      10);

  return ret;
}

int32_t CheckTuningImgsysURZ6TReg(const mtk_img_uapi_meta_raw_stats_cfg& meta) {
  int32_t ret = 0;

  CHECK_BOUNDARY(ret, meta.prot.urz6t_p1a_param.urz6t_rsz_c42_interp_en, 0, 1);
  CHECK_BOUNDARY(
      ret, meta.prot.urz6t_p1a_param.urz6t_rsz_etc_chroma_curve_select, 0, 7);
  CHECK_BOUNDARY(ret, meta.prot.urz6t_p1a_param.urz6t_rsz_etc_luma_curve_select,
                 0, 7);
  CHECK_BOUNDARY(
      ret, meta.prot.urz6t_p1a_param.urz6t_rsz_etc_sim_prot_blend_mode, 0, 2);
  CHECK_BOUNDARY(ret, meta.prot.urz6t_p1a_param.urz6t_rsz_etc_sim_prot_en, 0,
                 1);
  CHECK_BOUNDARY(ret, meta.prot.urz6t_p1a_param.urz6t_rsz_etc_ring_ctrl_en, 0,
                 1);
  CHECK_BOUNDARY(ret, meta.prot.urz6t_p1a_param.urz6t_rsz_etc_switch_max_min_en,
                 0, 1);
  CHECK_BOUNDARY(ret, meta.prot.urz6t_p1a_param.urz6t_rsz_etc_chroma_en, 0, 1);
  CHECK_BOUNDARY(ret, meta.prot.urz6t_p1b_param.urz6t_rsz_c42_interp_en, 0, 1);
  CHECK_BOUNDARY(
      ret, meta.prot.urz6t_p1b_param.urz6t_rsz_etc_chroma_curve_select, 0, 7);
  CHECK_BOUNDARY(ret, meta.prot.urz6t_p1b_param.urz6t_rsz_etc_luma_curve_select,
                 0, 7);
  CHECK_BOUNDARY(
      ret, meta.prot.urz6t_p1b_param.urz6t_rsz_etc_sim_prot_blend_mode, 0, 2);
  CHECK_BOUNDARY(ret, meta.prot.urz6t_p1b_param.urz6t_rsz_etc_sim_prot_en, 0,
                 1);
  CHECK_BOUNDARY(ret, meta.prot.urz6t_p1b_param.urz6t_rsz_etc_ring_ctrl_en, 0,
                 1);
  CHECK_BOUNDARY(ret, meta.prot.urz6t_p1b_param.urz6t_rsz_etc_switch_max_min_en,
                 0, 1);
  CHECK_BOUNDARY(ret, meta.prot.urz6t_p1b_param.urz6t_rsz_etc_chroma_en, 0, 1);
  CHECK_BOUNDARY(ret,
                 meta.prot.urz6t_p1a.URZ6T_RSZ_ETC_CONTROL.bits
                     .URZ6T_RSZ_ETC_SIM_PROT_BLEND_MODE,
                 0, 2);
  CHECK_BOUNDARY(ret,
                 meta.prot.urz6t_p1a.URZ6T_RSZ_ETC_SWITCH_MAX_MIN_1.bits
                     .URZ6T_RSZ_ETC_SWITCH_BLEND_W2,
                 0, 16);
  CHECK_BOUNDARY(ret,
                 meta.prot.urz6t_p1a.URZ6T_RSZ_ETC_SWITCH_MAX_MIN_1.bits
                     .URZ6T_RSZ_ETC_SWITCH_BLEND_W1,
                 0, 16);
  CHECK_BOUNDARY(ret,
                 meta.prot.urz6t_p1a.URZ6T_RSZ_ETC_RING_CONTROL_GAINCONTROL_3
                     .bits.URZ6T_RSZ_ETC_RING_CTRL_GAINCONTROL_BOUND,
                 0, 256);
  CHECK_BOUNDARY(ret,
                 meta.prot.urz6t_p1a.URZ6T_RSZ_ETC_RING_CONTROL_GAINCONTROL_3
                     .bits.URZ6T_RSZ_ETC_RING_CTRL_GAINCONTROL_LIMIT,
                 0, 256);
  CHECK_BOUNDARY(
      ret,
      meta.prot.urz6t_p1a.URZ6T_RSZ_ETC_SIMILARITY_PROTECTION_GAINCONTROL_3.bits
          .URZ6T_RSZ_ETC_SIM_PROT_GAINCONTROL_BOUND,
      0, 64);
  CHECK_BOUNDARY(
      ret,
      meta.prot.urz6t_p1a.URZ6T_RSZ_ETC_SIMILARITY_PROTECTION_GAINCONTROL_3.bits
          .URZ6T_RSZ_ETC_SIM_PROT_GAINCONTROL_LIMIT,
      0, 64);
  CHECK_BOUNDARY(
      ret, meta.prot.urz6t_p1a.URZ6T_RSZ_ETC_BLEND.bits.URZ6T_RSZ_ETC_BLEND, 0,
      16);
  CHECK_BOUNDARY(ret,
                 meta.prot.urz6t_p1b.URZ6T_RSZ_ETC_CONTROL.bits
                     .URZ6T_RSZ_ETC_SIM_PROT_BLEND_MODE,
                 0, 2);
  CHECK_BOUNDARY(ret,
                 meta.prot.urz6t_p1b.URZ6T_RSZ_ETC_SWITCH_MAX_MIN_1.bits
                     .URZ6T_RSZ_ETC_SWITCH_BLEND_W2,
                 0, 16);
  CHECK_BOUNDARY(ret,
                 meta.prot.urz6t_p1b.URZ6T_RSZ_ETC_SWITCH_MAX_MIN_1.bits
                     .URZ6T_RSZ_ETC_SWITCH_BLEND_W1,
                 0, 16);
  CHECK_BOUNDARY(ret,
                 meta.prot.urz6t_p1b.URZ6T_RSZ_ETC_RING_CONTROL_GAINCONTROL_3
                     .bits.URZ6T_RSZ_ETC_RING_CTRL_GAINCONTROL_BOUND,
                 0, 256);
  CHECK_BOUNDARY(ret,
                 meta.prot.urz6t_p1b.URZ6T_RSZ_ETC_RING_CONTROL_GAINCONTROL_3
                     .bits.URZ6T_RSZ_ETC_RING_CTRL_GAINCONTROL_LIMIT,
                 0, 256);
  CHECK_BOUNDARY(
      ret,
      meta.prot.urz6t_p1b.URZ6T_RSZ_ETC_SIMILARITY_PROTECTION_GAINCONTROL_3.bits
          .URZ6T_RSZ_ETC_SIM_PROT_GAINCONTROL_BOUND,
      0, 64);
  CHECK_BOUNDARY(
      ret,
      meta.prot.urz6t_p1b.URZ6T_RSZ_ETC_SIMILARITY_PROTECTION_GAINCONTROL_3.bits
          .URZ6T_RSZ_ETC_SIM_PROT_GAINCONTROL_LIMIT,
      0, 64);
  CHECK_BOUNDARY(
      ret, meta.prot.urz6t_p1b.URZ6T_RSZ_ETC_BLEND.bits.URZ6T_RSZ_ETC_BLEND, 0,
      16);

  return ret;
}

int32_t CheckTuningImgsysAKSReg(const mtk_img_uapi_meta_raw_stats_cfg& meta) {
  int32_t ret = 0;

  CHECK_BOUNDARY(ret, meta.prot.aks_d1.AKS_TUNING.bits.AKS_BLND_WT, 0, 64);

  return ret;
}

int32_t CheckTuningImgsysBPCReg(const mtk_img_uapi_meta_raw_stats_cfg& meta) {
  int32_t ret = 0;

  CHECK_BOUNDARY(ret, meta.prot.bpc_t1.BPC_BPC_BLD_2.bits.BPC_BPC_SEMI_RATIO, 0,
                 64);
  CHECK_BOUNDARY(ret, meta.prot.bpc_t1.BPC_BPC_BLD_2.bits.BPC_BPC_BLD0, 0, 64);
  CHECK_BOUNDARY(ret, meta.prot.bpc_t1.BPC_BPC_BLD_2.bits.BPC_BPC_BLD1, 0, 64);
  CHECK_BOUNDARY(ret, meta.prot.bpc_t1.BPC_PDC_CON.bits.BPC_PDC_MODE, 0, 2);
  CHECK_BOUNDARY(
      ret, meta.prot.bpc_t1.BPC_PDC_DIFF_TH_GR_SLP.bits.BPC_PDC_DIFF_TH_GR_SLP3,
      0, 64);
  CHECK_BOUNDARY(
      ret, meta.prot.bpc_t1.BPC_PDC_DIFF_TH_GR_SLP.bits.BPC_PDC_DIFF_TH_GR_SLP2,
      0, 64);
  CHECK_BOUNDARY(
      ret, meta.prot.bpc_t1.BPC_PDC_DIFF_TH_GR_SLP.bits.BPC_PDC_DIFF_TH_GR_SLP1,
      0, 64);
  CHECK_BOUNDARY(
      ret, meta.prot.bpc_t1.BPC_PDC_DIFF_TH_GB_SLP.bits.BPC_PDC_DIFF_TH_GB_SLP3,
      0, 64);
  CHECK_BOUNDARY(
      ret, meta.prot.bpc_t1.BPC_PDC_DIFF_TH_GB_SLP.bits.BPC_PDC_DIFF_TH_GB_SLP2,
      0, 64);
  CHECK_BOUNDARY(
      ret, meta.prot.bpc_t1.BPC_PDC_DIFF_TH_GB_SLP.bits.BPC_PDC_DIFF_TH_GB_SLP1,
      0, 64);
  CHECK_BOUNDARY(
      ret, meta.prot.bpc_t1.BPC_PDC_DIFF_TH_R_SLP.bits.BPC_PDC_DIFF_TH_R_SLP3,
      0, 64);
  CHECK_BOUNDARY(
      ret, meta.prot.bpc_t1.BPC_PDC_DIFF_TH_R_SLP.bits.BPC_PDC_DIFF_TH_R_SLP2,
      0, 64);
  CHECK_BOUNDARY(
      ret, meta.prot.bpc_t1.BPC_PDC_DIFF_TH_R_SLP.bits.BPC_PDC_DIFF_TH_R_SLP1,
      0, 64);
  CHECK_BOUNDARY(
      ret, meta.prot.bpc_t1.BPC_PDC_DIFF_TH_B_SLP.bits.BPC_PDC_DIFF_TH_B_SLP3,
      0, 64);
  CHECK_BOUNDARY(
      ret, meta.prot.bpc_t1.BPC_PDC_DIFF_TH_B_SLP.bits.BPC_PDC_DIFF_TH_B_SLP2,
      0, 64);
  CHECK_BOUNDARY(
      ret, meta.prot.bpc_t1.BPC_PDC_DIFF_TH_B_SLP.bits.BPC_PDC_DIFF_TH_B_SLP1,
      0, 64);
  CHECK_BOUNDARY_SIGN(
      ret, 13, meta.prot.bpc_t1.BPC_BPC_OBC_ZOFST.bits.BPC_OBC_ZOFST, -4095, 0);

  return ret;
}

int32_t CheckTuningImgsysCSMCSReg(const mtk_img_uapi_meta_raw_stats_cfg& meta) {
  int32_t ret = 0;

  CHECK_BOUNDARY(ret, meta.prot.csmcs_d1.CSMCS_MODE_SET.bits.CSMCS_MODE_SETTING,
                 0, 16);

  return ret;
}

int32_t CheckTuningImgsysG2CReg(const mtk_img_uapi_meta_raw_stats_cfg& meta) {
  int32_t ret = 0;

  CHECK_BOUNDARY_SIGN(ret, 15, meta.prot.g2c_t1.G2C_CONV_0B.bits.G2C_Y_OFST,
                      -1024, 1023);
  CHECK_BOUNDARY_SIGN(ret, 14, meta.prot.g2c_t1.G2C_CONV_1B.bits.G2C_U_OFST,
                      -512, 511);
  CHECK_BOUNDARY_SIGN(ret, 14, meta.prot.g2c_t1.G2C_CONV_2B.bits.G2C_V_OFST,
                      -512, 511);

  return ret;
}

int32_t CheckTuningImgsysHLRReg(const mtk_img_uapi_meta_raw_stats_cfg& meta) {
  int32_t ret = 0;

  CHECK_BOUNDARY(ret, meta.prot.hlr_t1.HLR_EST_Y0.bits.HLR_SAT_0, 0, 4096);
  CHECK_BOUNDARY(ret, meta.prot.hlr_t1.HLR_EST_Y0.bits.HLR_SAT_1, 0, 4096);
  CHECK_BOUNDARY(ret, meta.prot.hlr_t1.HLR_EST_Y1.bits.HLR_SAT_2, 0, 4096);
  CHECK_BOUNDARY(ret, meta.prot.hlr_t1.HLR_EST_Y1.bits.HLR_SAT_3, 0, 4096);
  CHECK_BOUNDARY(ret, meta.prot.hlr_t1.HLR_EST_Y2.bits.HLR_SAT_4, 0, 4096);
  CHECK_BOUNDARY(ret, meta.prot.hlr_t1.HLR_EST_Y2.bits.HLR_SAT_5, 0, 4096);
  CHECK_BOUNDARY(ret, meta.prot.hlr_t1.HLR_EST_Y3.bits.HLR_SAT_6, 0, 4096);
  CHECK_BOUNDARY(ret, meta.prot.hlr_t1.HLR_EST_Y3.bits.HLR_SAT_7, 0, 4096);
  CHECK_BOUNDARY(ret, meta.prot.hlr_t1.HLR_EST_X0.bits.HLR_NODE_0, 0, 0);
  CHECK_BOUNDARY(ret, meta.prot.hlr_t1.HLR_EST_X0.bits.HLR_NODE_1, 0, 4096);
  CHECK_BOUNDARY(ret, meta.prot.hlr_t1.HLR_EST_X1.bits.HLR_NODE_2, 0, 4096);
  CHECK_BOUNDARY(ret, meta.prot.hlr_t1.HLR_EST_X1.bits.HLR_NODE_3, 0, 4096);
  CHECK_BOUNDARY(ret, meta.prot.hlr_t1.HLR_EST_X2.bits.HLR_NODE_4, 0, 4096);
  CHECK_BOUNDARY(ret, meta.prot.hlr_t1.HLR_EST_X2.bits.HLR_NODE_5, 0, 4096);
  CHECK_BOUNDARY(ret, meta.prot.hlr_t1.HLR_EST_X3.bits.HLR_NODE_6, 0, 4096);
  CHECK_BOUNDARY(ret, meta.prot.hlr_t1.HLR_EST_X3.bits.HLR_NODE_7, 0, 4096);
  CHECK_BOUNDARY(ret, meta.prot.hlr_t1.HLR_LMG.bits.HLR_BLD_FG, 0, 32);
  CHECK_BOUNDARY(ret, meta.prot.hlr_t1.HLR_EST_DYN.bits.HLR_RED_PRT_STR, 0, 16);
  CHECK_BOUNDARY(ret, meta.prot.hlr_t1.HLR_EST_DYN.bits.HLR_BLUE_PRT_STR, 0,
                 16);
  CHECK_BOUNDARY(ret, meta.prot.hlr_t1.HLR_EST_DYN.bits.HLR_MAX_RAT, 0, 4);
  CHECK_BOUNDARY(ret, meta.prot.hlr_t1.HLR_LINK.bits.HLR_LKSHFT, 0, 20);

  return ret;
}

int32_t CheckTuningImgsysLTMReg(const mtk_img_uapi_meta_raw_stats_cfg& meta) {
  int32_t ret = 0;

  CHECK_BOUNDARY(ret, meta.prot.ltm_t1.LTM_BLK_NUM.bits.LTM_BLK_X_NUM, 1, 12);
  CHECK_BOUNDARY(ret, meta.prot.ltm_t1.LTM_BLK_NUM.bits.LTM_BLK_Y_NUM, 1, 9);
  CHECK_BOUNDARY(
      ret, meta.prot.ltm_t1.LTM_MAX_DIV.bits.LTM_CLIP_TH_ALPHA_BASE_SHIFT_BIT,
      0, 28);
  CHECK_BOUNDARY(ret, meta.prot.ltm_t1.LTM_CLIP_TH.bits.LTM_CLIP_TH, 4095,
                 4194303);
  CHECK_BOUNDARY(ret, meta.prot.ltm_t1.LTM_CLIP_TH.bits.LTM_WGT_BSH, 0, 12);
  CHECK_BOUNDARY(ret, meta.prot.ltm_t1.LTM_GAIN_MAP.bits.LTM_NONTRAN_MAP_TYPE,
                 0, 8);
  CHECK_BOUNDARY(ret, meta.prot.ltm_t1.LTM_GAIN_MAP.bits.LTM_TRAN_MAP_TYPE, 0,
                 8);
  CHECK_BOUNDARY(ret, meta.prot.ltm_t1.LTM_GAIN_MAP.bits.LTM_TRAN_WGT_TYPE, 0,
                 2);
  CHECK_BOUNDARY(ret, meta.prot.ltm_t1.LTM_GAIN_MAP.bits.LTM_TRAN_WGT, 0, 16);
  CHECK_BOUNDARY(ret, meta.prot.ltm_t1.LTM_OUT_STR.bits.LTM_OUT_STR, 0, 16);

  return ret;
}

int32_t CheckTuningImgsysOBCReg(const mtk_img_uapi_meta_raw_stats_cfg& meta) {
  int32_t ret = 0;

  CHECK_BOUNDARY(ret, meta.prot.obc_t1.OBC_DBS.bits.OBC_DBS_RATIO, 0, 16);
  CHECK_BOUNDARY_SIGN(ret, 22, meta.prot.obc_t1.OBC_OFFSET_R.bits.OBC_OFST_R,
                      -2097151, 0);
  CHECK_BOUNDARY_SIGN(ret, 22, meta.prot.obc_t1.OBC_OFFSET_GR.bits.OBC_OFST_GR,
                      -2097151, 0);
  CHECK_BOUNDARY_SIGN(ret, 22, meta.prot.obc_t1.OBC_OFFSET_GB.bits.OBC_OFST_GB,
                      -2097151, 0);
  CHECK_BOUNDARY_SIGN(ret, 22, meta.prot.obc_t1.OBC_OFFSET_B.bits.OBC_OFST_B,
                      -2097151, 0);
  CHECK_BOUNDARY(ret, meta.prot.obc_t1.OBC_FRAC_OFST_RB.bits.OBC_OFST_SH_R, 0,
                 10);
  CHECK_BOUNDARY(ret, meta.prot.obc_t1.OBC_FRAC_OFST_RB.bits.OBC_OFST_FRA_R, 0,
                 1023);
  CHECK_BOUNDARY(ret, meta.prot.obc_t1.OBC_FRAC_OFST_RB.bits.OBC_OFST_SH_B, 0,
                 10);
  CHECK_BOUNDARY(ret, meta.prot.obc_t1.OBC_FRAC_OFST_RB.bits.OBC_OFST_FRA_B, 0,
                 1023);
  CHECK_BOUNDARY(ret, meta.prot.obc_t1.OBC_FRAC_OFST_G.bits.OBC_OFST_SH_GR, 0,
                 10);
  CHECK_BOUNDARY(ret, meta.prot.obc_t1.OBC_FRAC_OFST_G.bits.OBC_OFST_FRA_GR, 0,
                 1023);
  CHECK_BOUNDARY(ret, meta.prot.obc_t1.OBC_FRAC_OFST_G.bits.OBC_OFST_SH_GB, 0,
                 10);
  CHECK_BOUNDARY(ret, meta.prot.obc_t1.OBC_FRAC_OFST_G.bits.OBC_OFST_FRA_GB, 0,
                 1023);
  CHECK_BOUNDARY(ret, meta.prot.obc_t1.OBC_GRAY_BLD_0.bits.OBC_NORM_BIT, 10,
                 24);
  CHECK_BOUNDARY(ret, meta.prot.obc_t1.OBC_GRAY_BLD_0.bits.OBC_BLD_MXRT, 0,
                 256);
  CHECK_BOUNDARY(ret, meta.prot.obc_t1.OBC_GRAY_BLD_1.bits.OBC_BLD_SLP, 0,
                 4080);

  return ret;
}

int32_t CheckTuningImgsysQBPCReg(const mtk_img_uapi_meta_raw_stats_cfg& meta) {
  int32_t ret = 0;

  CHECK_BOUNDARY(ret, meta.prot.qbpc_t1.QBPC_BPD_R1_CTL_5.bits.QBPC_R1_DS2, 0,
                 4);
  CHECK_BOUNDARY(ret, meta.prot.qbpc_t1.QBPC_BPD_R1_CTL_5.bits.QBPC_R1_DS1, 0,
                 10);
  CHECK_BOUNDARY(ret, meta.prot.qbpc_t1.QBPC_BPD_R2_CTL_5.bits.QBPC_R2_DS1, 0,
                 10);
  CHECK_BOUNDARY(ret, meta.prot.qbpc_t1.QBPC_BPD_R3_CTL_5.bits.QBPC_R3_DS1, 0,
                 6);
  CHECK_BOUNDARY(ret, meta.prot.qbpc_t1.QBPC_BPD_R4_CTL_5.bits.QBPC_R4_DS1, 0,
                 4);
  CHECK_BOUNDARY(ret, meta.prot.qbpc_t1.QBPC_BPD_R5_CTL_1.bits.QBPC_R5_THD_GN2,
                 0, 32);
  CHECK_BOUNDARY(ret, meta.prot.qbpc_t1.QBPC_BPD_R5_CTL_1.bits.QBPC_R5_THD_GN1,
                 0, 32);

  return ret;
}

int32_t CheckTuningImgsysQRMReg(const mtk_img_uapi_meta_raw_stats_cfg& meta) {
  int32_t ret = 0;

  CHECK_BOUNDARY(ret, meta.prot.qrm_t1.QRM_GPE_CTL1.bits.QRM_HV_CDG_RAT, 0, 32);
  CHECK_BOUNDARY(ret, meta.prot.qrm_t1.QRM_GPE_CTL2.bits.QRM_DA_CDG_RAT, 0, 32);
  CHECK_BOUNDARY_SIGN(ret, 12, meta.prot.qrm_t1.QRM_OBC1.bits.QRM_OBC_OFST_B,
                      -2047, 0);
  CHECK_BOUNDARY_SIGN(ret, 12, meta.prot.qrm_t1.QRM_OBC1.bits.QRM_OBC_OFST_R,
                      -2047, 0);
  CHECK_BOUNDARY_SIGN(ret, 12, meta.prot.qrm_t1.QRM_OBC2.bits.QRM_OBC_OFST_GB,
                      -2047, 0);
  CHECK_BOUNDARY_SIGN(ret, 12, meta.prot.qrm_t1.QRM_OBC2.bits.QRM_OBC_OFST_GR,
                      -2047, 0);
  CHECK_BOUNDARY(ret, meta.prot.qrm_t1.QRM_WBG1.bits.QRM_WB_GN_B, 128, 2047);
  CHECK_BOUNDARY(ret, meta.prot.qrm_t1.QRM_WBG1.bits.QRM_WB_GN_R, 128, 2047);
  CHECK_BOUNDARY(ret, meta.prot.qrm_t1.QRM_WBG2.bits.QRM_WB_GN_GB, 128, 2047);
  CHECK_BOUNDARY(ret, meta.prot.qrm_t1.QRM_WBG2.bits.QRM_WB_GN_GR, 128, 2047);
  CHECK_BOUNDARY(ret, meta.prot.qrm_t1.QRM_WBG3.bits.QRM_WB_IGN_B, 128, 2047);
  CHECK_BOUNDARY(ret, meta.prot.qrm_t1.QRM_WBG3.bits.QRM_WB_IGN_R, 128, 2047);
  CHECK_BOUNDARY(ret, meta.prot.qrm_t1.QRM_WBG4.bits.QRM_WB_IGN_GB, 128, 2047);
  CHECK_BOUNDARY(ret, meta.prot.qrm_t1.QRM_WBG4.bits.QRM_WB_IGN_GR, 128, 2047);

  return ret;
}

int32_t CheckTuningImgsysRECReg(const mtk_img_uapi_meta_raw_stats_cfg& meta) {
  int32_t ret = 0;

  CHECK_BOUNDARY(ret, meta.prot.rec_d1.REC_COR.bits.REC_C_COR_SL, 0, 256);

  return ret;
}

int32_t CheckTuningImgsysRGBWMReg(const mtk_img_uapi_meta_raw_stats_cfg& meta) {
  int32_t ret = 0;

  CHECK_BOUNDARY(ret, meta.prot.rgbwm_t1.RGBWM_GEN_CTL.bits.RGBWM_MRG_RT, 0,
                 256);

  return ret;
}

int32_t CheckTuningImgsysTCYReg(const mtk_img_uapi_meta_raw_stats_cfg& meta) {
  int32_t ret = 0;

  CHECK_BOUNDARY(ret, meta.prot.tcy_t1.TCY_TC_G1.bits.TCY_TC_P1, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_t1.TCY_TC_G1.bits.TCY_TC_P2, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_t1.TCY_TC_G2.bits.TCY_TC_P3, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_t1.TCY_TC_G2.bits.TCY_TC_P4, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_t1.TCY_TC_G3.bits.TCY_TC_P5, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_t1.TCY_TC_G3.bits.TCY_TC_P6, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_t1.TCY_TC_G4.bits.TCY_TC_P7, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_t1.TCY_TC_G4.bits.TCY_TC_P8, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_t1.TCY_TC_G5.bits.TCY_TC_P9, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_t1.TCY_TC_G5.bits.TCY_TC_P10, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_t1.TCY_TC_G6.bits.TCY_TC_P11, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_t1.TCY_TC_G6.bits.TCY_TC_P12, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_t1.TCY_TC_G7.bits.TCY_TC_P13, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_t1.TCY_TC_G7.bits.TCY_TC_P14, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_t1.TCY_TC_G8.bits.TCY_TC_P15, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_t1.TCY_TC_G8.bits.TCY_TC_P16, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_t1.TCY_TC_G9.bits.TCY_TC_P17, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_t1.TCY_TC_G9.bits.TCY_TC_P18, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_t1.TCY_TC_G10.bits.TCY_TC_P19, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_t1.TCY_TC_G10.bits.TCY_TC_P20, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_t1.TCY_TC_G11.bits.TCY_TC_P21, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_t1.TCY_TC_G11.bits.TCY_TC_P22, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_t1.TCY_TC_G12.bits.TCY_TC_P23, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_t1.TCY_TC_G12.bits.TCY_TC_P24, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_t1.TCY_TC_G13.bits.TCY_TC_P25, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_t1.TCY_TC_G13.bits.TCY_TC_P26, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_t1.TCY_TC_G14.bits.TCY_TC_P27, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_t1.TCY_TC_G14.bits.TCY_TC_P28, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_t1.TCY_TC_G15.bits.TCY_TC_P29, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_t1.TCY_TC_G15.bits.TCY_TC_P30, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_t1.TCY_TC_G16.bits.TCY_TC_P31, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_t1.TCY_TC_G16.bits.TCY_TC_P32, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_t1.TCY_TC_G17.bits.TCY_TC_P33, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_t1.TCY_TC_G17.bits.TCY_TC_P34, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_t1.TCY_TC_G18.bits.TCY_TC_P35, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_t1.TCY_TC_G18.bits.TCY_TC_P36, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_t1.TCY_TC_G19.bits.TCY_TC_P37, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_t1.TCY_TC_G19.bits.TCY_TC_P38, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_t1.TCY_TC_G20.bits.TCY_TC_P39, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_t1.TCY_TC_G20.bits.TCY_TC_P40, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_t1.TCY_TC_G21.bits.TCY_TC_P41, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_t1.TCY_TC_G21.bits.TCY_TC_P42, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_t1.TCY_TC_G22.bits.TCY_TC_P43, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_t1.TCY_TC_G22.bits.TCY_TC_P44, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_t1.TCY_TC_G23.bits.TCY_TC_P45, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_t1.TCY_TC_G23.bits.TCY_TC_P46, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_t1.TCY_TC_G24.bits.TCY_TC_P47, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_t1.TCY_TC_G24.bits.TCY_TC_P48, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_t1.TCY_TC_G25.bits.TCY_TC_P49, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_t1.TCY_TC_G25.bits.TCY_TC_P50, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_t1.TCY_TC_G26.bits.TCY_TC_P51, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_t1.TCY_TC_G26.bits.TCY_TC_P52, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_t1.TCY_TC_G27.bits.TCY_TC_P53, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_t1.TCY_TC_G27.bits.TCY_TC_P54, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_t1.TCY_TC_G28.bits.TCY_TC_P55, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_t1.TCY_TC_G28.bits.TCY_TC_P56, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_t1.TCY_TC_G29.bits.TCY_TC_P57, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_t1.TCY_TC_G29.bits.TCY_TC_P58, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_t1.TCY_TC_G30.bits.TCY_TC_P59, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_t1.TCY_TC_G30.bits.TCY_TC_P60, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_t1.TCY_TC_G31.bits.TCY_TC_P61, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_t1.TCY_TC_G31.bits.TCY_TC_P62, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_t1.TCY_TC_G32.bits.TCY_TC_P63, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_t1.TCY_TC_G32.bits.TCY_TC_P64, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_t2.TCY_TC_G1.bits.TCY_TC_P1, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_t2.TCY_TC_G1.bits.TCY_TC_P2, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_t2.TCY_TC_G2.bits.TCY_TC_P3, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_t2.TCY_TC_G2.bits.TCY_TC_P4, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_t2.TCY_TC_G3.bits.TCY_TC_P5, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_t2.TCY_TC_G3.bits.TCY_TC_P6, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_t2.TCY_TC_G4.bits.TCY_TC_P7, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_t2.TCY_TC_G4.bits.TCY_TC_P8, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_t2.TCY_TC_G5.bits.TCY_TC_P9, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_t2.TCY_TC_G5.bits.TCY_TC_P10, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_t2.TCY_TC_G6.bits.TCY_TC_P11, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_t2.TCY_TC_G6.bits.TCY_TC_P12, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_t2.TCY_TC_G7.bits.TCY_TC_P13, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_t2.TCY_TC_G7.bits.TCY_TC_P14, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_t2.TCY_TC_G8.bits.TCY_TC_P15, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_t2.TCY_TC_G8.bits.TCY_TC_P16, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_t2.TCY_TC_G9.bits.TCY_TC_P17, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_t2.TCY_TC_G9.bits.TCY_TC_P18, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_t2.TCY_TC_G10.bits.TCY_TC_P19, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_t2.TCY_TC_G10.bits.TCY_TC_P20, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_t2.TCY_TC_G11.bits.TCY_TC_P21, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_t2.TCY_TC_G11.bits.TCY_TC_P22, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_t2.TCY_TC_G12.bits.TCY_TC_P23, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_t2.TCY_TC_G12.bits.TCY_TC_P24, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_t2.TCY_TC_G13.bits.TCY_TC_P25, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_t2.TCY_TC_G13.bits.TCY_TC_P26, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_t2.TCY_TC_G14.bits.TCY_TC_P27, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_t2.TCY_TC_G14.bits.TCY_TC_P28, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_t2.TCY_TC_G15.bits.TCY_TC_P29, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_t2.TCY_TC_G15.bits.TCY_TC_P30, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_t2.TCY_TC_G16.bits.TCY_TC_P31, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_t2.TCY_TC_G16.bits.TCY_TC_P32, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_t2.TCY_TC_G17.bits.TCY_TC_P33, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_t2.TCY_TC_G17.bits.TCY_TC_P34, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_t2.TCY_TC_G18.bits.TCY_TC_P35, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_t2.TCY_TC_G18.bits.TCY_TC_P36, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_t2.TCY_TC_G19.bits.TCY_TC_P37, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_t2.TCY_TC_G19.bits.TCY_TC_P38, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_t2.TCY_TC_G20.bits.TCY_TC_P39, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_t2.TCY_TC_G20.bits.TCY_TC_P40, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_t2.TCY_TC_G21.bits.TCY_TC_P41, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_t2.TCY_TC_G21.bits.TCY_TC_P42, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_t2.TCY_TC_G22.bits.TCY_TC_P43, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_t2.TCY_TC_G22.bits.TCY_TC_P44, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_t2.TCY_TC_G23.bits.TCY_TC_P45, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_t2.TCY_TC_G23.bits.TCY_TC_P46, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_t2.TCY_TC_G24.bits.TCY_TC_P47, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_t2.TCY_TC_G24.bits.TCY_TC_P48, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_t2.TCY_TC_G25.bits.TCY_TC_P49, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_t2.TCY_TC_G25.bits.TCY_TC_P50, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_t2.TCY_TC_G26.bits.TCY_TC_P51, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_t2.TCY_TC_G26.bits.TCY_TC_P52, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_t2.TCY_TC_G27.bits.TCY_TC_P53, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_t2.TCY_TC_G27.bits.TCY_TC_P54, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_t2.TCY_TC_G28.bits.TCY_TC_P55, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_t2.TCY_TC_G28.bits.TCY_TC_P56, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_t2.TCY_TC_G29.bits.TCY_TC_P57, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_t2.TCY_TC_G29.bits.TCY_TC_P58, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_t2.TCY_TC_G30.bits.TCY_TC_P59, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_t2.TCY_TC_G30.bits.TCY_TC_P60, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_t2.TCY_TC_G31.bits.TCY_TC_P61, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_t2.TCY_TC_G31.bits.TCY_TC_P62, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_t2.TCY_TC_G32.bits.TCY_TC_P63, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_t2.TCY_TC_G32.bits.TCY_TC_P64, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_t5.TCY_TC_G1.bits.TCY_TC_P1, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_t5.TCY_TC_G1.bits.TCY_TC_P2, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_t5.TCY_TC_G2.bits.TCY_TC_P3, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_t5.TCY_TC_G2.bits.TCY_TC_P4, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_t5.TCY_TC_G3.bits.TCY_TC_P5, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_t5.TCY_TC_G3.bits.TCY_TC_P6, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_t5.TCY_TC_G4.bits.TCY_TC_P7, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_t5.TCY_TC_G4.bits.TCY_TC_P8, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_t5.TCY_TC_G5.bits.TCY_TC_P9, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_t5.TCY_TC_G5.bits.TCY_TC_P10, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_t5.TCY_TC_G6.bits.TCY_TC_P11, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_t5.TCY_TC_G6.bits.TCY_TC_P12, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_t5.TCY_TC_G7.bits.TCY_TC_P13, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_t5.TCY_TC_G7.bits.TCY_TC_P14, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_t5.TCY_TC_G8.bits.TCY_TC_P15, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_t5.TCY_TC_G8.bits.TCY_TC_P16, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_t5.TCY_TC_G9.bits.TCY_TC_P17, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_t5.TCY_TC_G9.bits.TCY_TC_P18, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_t5.TCY_TC_G10.bits.TCY_TC_P19, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_t5.TCY_TC_G10.bits.TCY_TC_P20, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_t5.TCY_TC_G11.bits.TCY_TC_P21, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_t5.TCY_TC_G11.bits.TCY_TC_P22, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_t5.TCY_TC_G12.bits.TCY_TC_P23, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_t5.TCY_TC_G12.bits.TCY_TC_P24, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_t5.TCY_TC_G13.bits.TCY_TC_P25, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_t5.TCY_TC_G13.bits.TCY_TC_P26, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_t5.TCY_TC_G14.bits.TCY_TC_P27, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_t5.TCY_TC_G14.bits.TCY_TC_P28, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_t5.TCY_TC_G15.bits.TCY_TC_P29, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_t5.TCY_TC_G15.bits.TCY_TC_P30, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_t5.TCY_TC_G16.bits.TCY_TC_P31, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_t5.TCY_TC_G16.bits.TCY_TC_P32, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_t5.TCY_TC_G17.bits.TCY_TC_P33, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_t5.TCY_TC_G17.bits.TCY_TC_P34, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_t5.TCY_TC_G18.bits.TCY_TC_P35, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_t5.TCY_TC_G18.bits.TCY_TC_P36, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_t5.TCY_TC_G19.bits.TCY_TC_P37, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_t5.TCY_TC_G19.bits.TCY_TC_P38, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_t5.TCY_TC_G20.bits.TCY_TC_P39, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_t5.TCY_TC_G20.bits.TCY_TC_P40, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_t5.TCY_TC_G21.bits.TCY_TC_P41, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_t5.TCY_TC_G21.bits.TCY_TC_P42, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_t5.TCY_TC_G22.bits.TCY_TC_P43, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_t5.TCY_TC_G22.bits.TCY_TC_P44, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_t5.TCY_TC_G23.bits.TCY_TC_P45, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_t5.TCY_TC_G23.bits.TCY_TC_P46, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_t5.TCY_TC_G24.bits.TCY_TC_P47, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_t5.TCY_TC_G24.bits.TCY_TC_P48, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_t5.TCY_TC_G25.bits.TCY_TC_P49, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_t5.TCY_TC_G25.bits.TCY_TC_P50, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_t5.TCY_TC_G26.bits.TCY_TC_P51, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_t5.TCY_TC_G26.bits.TCY_TC_P52, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_t5.TCY_TC_G27.bits.TCY_TC_P53, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_t5.TCY_TC_G27.bits.TCY_TC_P54, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_t5.TCY_TC_G28.bits.TCY_TC_P55, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_t5.TCY_TC_G28.bits.TCY_TC_P56, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_t5.TCY_TC_G29.bits.TCY_TC_P57, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_t5.TCY_TC_G29.bits.TCY_TC_P58, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_t5.TCY_TC_G30.bits.TCY_TC_P59, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_t5.TCY_TC_G30.bits.TCY_TC_P60, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_t5.TCY_TC_G31.bits.TCY_TC_P61, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_t5.TCY_TC_G31.bits.TCY_TC_P62, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_t5.TCY_TC_G32.bits.TCY_TC_P63, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_t5.TCY_TC_G32.bits.TCY_TC_P64, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_d1.TCY_TC_G1.bits.TCY_TC_P1, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_d1.TCY_TC_G1.bits.TCY_TC_P2, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_d1.TCY_TC_G2.bits.TCY_TC_P3, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_d1.TCY_TC_G2.bits.TCY_TC_P4, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_d1.TCY_TC_G3.bits.TCY_TC_P5, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_d1.TCY_TC_G3.bits.TCY_TC_P6, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_d1.TCY_TC_G4.bits.TCY_TC_P7, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_d1.TCY_TC_G4.bits.TCY_TC_P8, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_d1.TCY_TC_G5.bits.TCY_TC_P9, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_d1.TCY_TC_G5.bits.TCY_TC_P10, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_d1.TCY_TC_G6.bits.TCY_TC_P11, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_d1.TCY_TC_G6.bits.TCY_TC_P12, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_d1.TCY_TC_G7.bits.TCY_TC_P13, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_d1.TCY_TC_G7.bits.TCY_TC_P14, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_d1.TCY_TC_G8.bits.TCY_TC_P15, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_d1.TCY_TC_G8.bits.TCY_TC_P16, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_d1.TCY_TC_G9.bits.TCY_TC_P17, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_d1.TCY_TC_G9.bits.TCY_TC_P18, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_d1.TCY_TC_G10.bits.TCY_TC_P19, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_d1.TCY_TC_G10.bits.TCY_TC_P20, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_d1.TCY_TC_G11.bits.TCY_TC_P21, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_d1.TCY_TC_G11.bits.TCY_TC_P22, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_d1.TCY_TC_G12.bits.TCY_TC_P23, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_d1.TCY_TC_G12.bits.TCY_TC_P24, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_d1.TCY_TC_G13.bits.TCY_TC_P25, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_d1.TCY_TC_G13.bits.TCY_TC_P26, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_d1.TCY_TC_G14.bits.TCY_TC_P27, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_d1.TCY_TC_G14.bits.TCY_TC_P28, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_d1.TCY_TC_G15.bits.TCY_TC_P29, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_d1.TCY_TC_G15.bits.TCY_TC_P30, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_d1.TCY_TC_G16.bits.TCY_TC_P31, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_d1.TCY_TC_G16.bits.TCY_TC_P32, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_d1.TCY_TC_G17.bits.TCY_TC_P33, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_d1.TCY_TC_G17.bits.TCY_TC_P34, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_d1.TCY_TC_G18.bits.TCY_TC_P35, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_d1.TCY_TC_G18.bits.TCY_TC_P36, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_d1.TCY_TC_G19.bits.TCY_TC_P37, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_d1.TCY_TC_G19.bits.TCY_TC_P38, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_d1.TCY_TC_G20.bits.TCY_TC_P39, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_d1.TCY_TC_G20.bits.TCY_TC_P40, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_d1.TCY_TC_G21.bits.TCY_TC_P41, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_d1.TCY_TC_G21.bits.TCY_TC_P42, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_d1.TCY_TC_G22.bits.TCY_TC_P43, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_d1.TCY_TC_G22.bits.TCY_TC_P44, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_d1.TCY_TC_G23.bits.TCY_TC_P45, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_d1.TCY_TC_G23.bits.TCY_TC_P46, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_d1.TCY_TC_G24.bits.TCY_TC_P47, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_d1.TCY_TC_G24.bits.TCY_TC_P48, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_d1.TCY_TC_G25.bits.TCY_TC_P49, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_d1.TCY_TC_G25.bits.TCY_TC_P50, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_d1.TCY_TC_G26.bits.TCY_TC_P51, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_d1.TCY_TC_G26.bits.TCY_TC_P52, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_d1.TCY_TC_G27.bits.TCY_TC_P53, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_d1.TCY_TC_G27.bits.TCY_TC_P54, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_d1.TCY_TC_G28.bits.TCY_TC_P55, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_d1.TCY_TC_G28.bits.TCY_TC_P56, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_d1.TCY_TC_G29.bits.TCY_TC_P57, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_d1.TCY_TC_G29.bits.TCY_TC_P58, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_d1.TCY_TC_G30.bits.TCY_TC_P59, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_d1.TCY_TC_G30.bits.TCY_TC_P60, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_d1.TCY_TC_G31.bits.TCY_TC_P61, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_d1.TCY_TC_G31.bits.TCY_TC_P62, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_d1.TCY_TC_G32.bits.TCY_TC_P63, 0, 1024);
  CHECK_BOUNDARY(ret, meta.prot.tcy_d1.TCY_TC_G32.bits.TCY_TC_P64, 0, 1024);

  return ret;
}

int32_t CheckTuningImgsysWBReg(const mtk_img_uapi_meta_raw_stats_cfg& meta) {
  int32_t ret = 0;

  CHECK_BOUNDARY(ret, meta.prot.wb_t1.WB_MULTI_NODE1.bits.WB_MULTI_NODE1, 1,
                 4194302);
  CHECK_BOUNDARY(ret, meta.prot.wb_t1.WB_MULTI_NODE2.bits.WB_MULTI_NODE2, 1,
                 4194302);
  CHECK_BOUNDARY_SIGN(ret, 26,
                      meta.prot.wb_t1.WB_MULTI_SLOPE0_0.bits.WB_MULTI_SLOPE0_B,
                      -33554431, 33554431);
  CHECK_BOUNDARY_SIGN(ret, 26,
                      meta.prot.wb_t1.WB_MULTI_SLOPE0_1.bits.WB_MULTI_SLOPE0_GB,
                      -33554431, 33554431);
  CHECK_BOUNDARY_SIGN(ret, 26,
                      meta.prot.wb_t1.WB_MULTI_SLOPE0_2.bits.WB_MULTI_SLOPE0_GR,
                      -33554431, 33554431);
  CHECK_BOUNDARY_SIGN(ret, 26,
                      meta.prot.wb_t1.WB_MULTI_SLOPE0_3.bits.WB_MULTI_SLOPE0_R,
                      -33554431, 33554431);
  CHECK_BOUNDARY_SIGN(ret, 26,
                      meta.prot.wb_t1.WB_MULTI_SLOPE1_0.bits.WB_MULTI_SLOPE1_B,
                      -33554431, 33554431);
  CHECK_BOUNDARY_SIGN(ret, 26,
                      meta.prot.wb_t1.WB_MULTI_SLOPE1_1.bits.WB_MULTI_SLOPE1_GB,
                      -33554431, 33554431);
  CHECK_BOUNDARY_SIGN(ret, 26,
                      meta.prot.wb_t1.WB_MULTI_SLOPE1_2.bits.WB_MULTI_SLOPE1_GR,
                      -33554431, 33554431);
  CHECK_BOUNDARY_SIGN(ret, 26,
                      meta.prot.wb_t1.WB_MULTI_SLOPE1_3.bits.WB_MULTI_SLOPE1_R,
                      -33554431, 33554431);
  CHECK_BOUNDARY_SIGN(ret, 26,
                      meta.prot.wb_t1.WB_MULTI_SLOPE2_0.bits.WB_MULTI_SLOPE2_B,
                      -33554431, 33554431);
  CHECK_BOUNDARY_SIGN(ret, 26,
                      meta.prot.wb_t1.WB_MULTI_SLOPE2_1.bits.WB_MULTI_SLOPE2_GB,
                      -33554431, 33554431);
  CHECK_BOUNDARY_SIGN(ret, 26,
                      meta.prot.wb_t1.WB_MULTI_SLOPE2_2.bits.WB_MULTI_SLOPE2_GR,
                      -33554431, 33554431);
  CHECK_BOUNDARY_SIGN(ret, 26,
                      meta.prot.wb_t1.WB_MULTI_SLOPE2_3.bits.WB_MULTI_SLOPE2_R,
                      -33554431, 33554431);

  return ret;
}

int32_t CheckTuningImgsysWPEReg(const mtk_img_uapi_meta_raw_stats_cfg& meta) {
  int32_t ret = 0;

  CHECK_BOUNDARY_SIGN(ret, 14, meta.prot.wpe_e1a.PSP_COEF0.bits.PSP_COEF0,
                      -4096, 4096);
  CHECK_BOUNDARY_SIGN(ret, 14, meta.prot.wpe_e1a.PSP_COEF0.bits.PSP_COEF1,
                      -4096, 4096);
  CHECK_BOUNDARY_SIGN(ret, 14, meta.prot.wpe_e1a.PSP_COEF2.bits.PSP_COEF2,
                      -4096, 4096);
  CHECK_BOUNDARY_SIGN(ret, 14, meta.prot.wpe_e1a.PSP_COEF2.bits.PSP_COEF3,
                      -4096, 4096);
  CHECK_BOUNDARY_SIGN(ret, 14, meta.prot.wpe_e1a.PSP_COEF4.bits.PSP_COEF4,
                      -4096, 4096);
  CHECK_BOUNDARY_SIGN(ret, 14, meta.prot.wpe_e1a.PSP_COEF4.bits.PSP_COEF5,
                      -4096, 4096);
  CHECK_BOUNDARY_SIGN(ret, 14, meta.prot.wpe_e1a.PSP_COEF6.bits.PSP_COEF6,
                      -4096, 4096);
  CHECK_BOUNDARY_SIGN(ret, 14, meta.prot.wpe_e1a.PSP_COEF6.bits.PSP_COEF7,
                      -4096, 4096);
  CHECK_BOUNDARY_SIGN(ret, 14, meta.prot.wpe_e1a.PSP_COEF8.bits.PSP_COEF8,
                      -4096, 4096);
  CHECK_BOUNDARY_SIGN(ret, 14, meta.prot.wpe_e1a.PSP_COEF8.bits.PSP_COEF9,
                      -4096, 4096);
  CHECK_BOUNDARY_SIGN(ret, 14, meta.prot.wpe_e1a.PSP_COEF10.bits.PSP_COEF10,
                      -4096, 4096);
  CHECK_BOUNDARY_SIGN(ret, 14, meta.prot.wpe_e1a.PSP_COEF10.bits.PSP_COEF11,
                      -4096, 4096);
  CHECK_BOUNDARY_SIGN(ret, 14, meta.prot.wpe_e1a.PSP_COEF12.bits.PSP_COEF12,
                      -4096, 4096);
  CHECK_BOUNDARY_SIGN(ret, 14, meta.prot.wpe_e1a.PSP_COEF12.bits.PSP_COEF13,
                      -4096, 4096);
  CHECK_BOUNDARY_SIGN(ret, 14, meta.prot.wpe_e1a.PSP_COEF14.bits.PSP_COEF14,
                      -4096, 4096);
  CHECK_BOUNDARY_SIGN(ret, 14, meta.prot.wpe_e1a.PSP_COEF14.bits.PSP_COEF15,
                      -4096, 4096);
  CHECK_BOUNDARY_SIGN(ret, 14, meta.prot.wpe_e1a.PSP_COEF16.bits.PSP_COEF16,
                      -4096, 4096);
  CHECK_BOUNDARY_SIGN(ret, 14, meta.prot.wpe_e1a.PSP_COEF16.bits.PSP_COEF17,
                      -4096, 4096);
  CHECK_BOUNDARY_SIGN(ret, 14, meta.prot.wpe_e1a.PSP_COEF18.bits.PSP_COEF18,
                      -4096, 4096);
  CHECK_BOUNDARY_SIGN(ret, 14, meta.prot.wpe_e1a.PSP_COEF18.bits.PSP_COEF19,
                      -4096, 4096);
  CHECK_BOUNDARY_SIGN(ret, 14, meta.prot.wpe_e1a.PSP_COEF20.bits.PSP_COEF20,
                      -4096, 4096);
  CHECK_BOUNDARY_SIGN(ret, 14, meta.prot.wpe_e1a.PSP_COEF20.bits.PSP_COEF21,
                      -4096, 4096);
  CHECK_BOUNDARY_SIGN(ret, 14, meta.prot.wpe_e1a.PSP_COEF22.bits.PSP_COEF22,
                      -4096, 4096);
  CHECK_BOUNDARY_SIGN(ret, 14, meta.prot.wpe_e1a.PSP_COEF22.bits.PSP_COEF23,
                      -4096, 4096);
  CHECK_BOUNDARY_SIGN(ret, 14, meta.prot.wpe_e1a.PSP_COEF24.bits.PSP_COEF24,
                      -4096, 4096);
  CHECK_BOUNDARY_SIGN(ret, 14, meta.prot.wpe_e1a.PSP_COEF24.bits.PSP_COEF25,
                      -4096, 4096);
  CHECK_BOUNDARY_SIGN(ret, 14, meta.prot.wpe_e1a.PSP_COEF26.bits.PSP_COEF26,
                      -4096, 4096);
  CHECK_BOUNDARY_SIGN(ret, 14, meta.prot.wpe_e1a.PSP_COEF26.bits.PSP_COEF27,
                      -4096, 4096);
  CHECK_BOUNDARY_SIGN(ret, 14, meta.prot.wpe_e1a.PSP_COEF28.bits.PSP_COEF28,
                      -4096, 4096);
  CHECK_BOUNDARY_SIGN(ret, 14, meta.prot.wpe_e1a.PSP_COEF28.bits.PSP_COEF29,
                      -4096, 4096);
  CHECK_BOUNDARY_SIGN(ret, 14, meta.prot.wpe_e1a.PSP_COEF30.bits.PSP_COEF30,
                      -4096, 4096);
  CHECK_BOUNDARY_SIGN(ret, 14, meta.prot.wpe_e1a.PSP_COEF30.bits.PSP_COEF31,
                      -4096, 4096);
  CHECK_BOUNDARY_SIGN(ret, 14, meta.prot.wpe_e1a.PSP_COEF32.bits.PSP_COEF32,
                      -4096, 4096);
  CHECK_BOUNDARY_SIGN(ret, 14, meta.prot.wpe_e1a.PSP_COEF32.bits.PSP_COEF33,
                      -4096, 4096);
  CHECK_BOUNDARY_SIGN(ret, 14, meta.prot.wpe_e1a.PSP_COEF34.bits.PSP_COEF34,
                      -4096, 4096);
  CHECK_BOUNDARY_SIGN(ret, 14, meta.prot.wpe_e1a.PSP_COEF34.bits.PSP_COEF35,
                      -4096, 4096);
  CHECK_BOUNDARY_SIGN(ret, 14, meta.prot.wpe_e1a.PSP_COEF36.bits.PSP_COEF36,
                      -4096, 4096);
  CHECK_BOUNDARY_SIGN(ret, 14, meta.prot.wpe_e1a.PSP_COEF36.bits.PSP_COEF37,
                      -4096, 4096);
  CHECK_BOUNDARY_SIGN(ret, 14, meta.prot.wpe_e1a.PSP_COEF38.bits.PSP_COEF38,
                      -4096, 4096);
  CHECK_BOUNDARY_SIGN(ret, 14, meta.prot.wpe_e1a.PSP_COEF38.bits.PSP_COEF39,
                      -4096, 4096);
  CHECK_BOUNDARY_SIGN(ret, 14, meta.prot.wpe_e1a.PSP_COEF40.bits.PSP_COEF40,
                      -4096, 4096);
  CHECK_BOUNDARY_SIGN(ret, 14, meta.prot.wpe_e1a.PSP_COEF40.bits.PSP_COEF41,
                      -4096, 4096);
  CHECK_BOUNDARY_SIGN(ret, 14, meta.prot.wpe_e1a.PSP_COEF42.bits.PSP_COEF42,
                      -4096, 4096);
  CHECK_BOUNDARY_SIGN(ret, 14, meta.prot.wpe_e1a.PSP_COEF42.bits.PSP_COEF43,
                      -4096, 4096);
  CHECK_BOUNDARY_SIGN(ret, 14, meta.prot.wpe_e1a.PSP_COEF44.bits.PSP_COEF44,
                      -4096, 4096);
  CHECK_BOUNDARY_SIGN(ret, 14, meta.prot.wpe_e1a.PSP_COEF44.bits.PSP_COEF45,
                      -4096, 4096);
  CHECK_BOUNDARY_SIGN(ret, 14, meta.prot.wpe_e1a.PSP_COEF46.bits.PSP_COEF46,
                      -4096, 4096);
  CHECK_BOUNDARY_SIGN(ret, 14, meta.prot.wpe_e1a.PSP_COEF46.bits.PSP_COEF47,
                      -4096, 4096);
  CHECK_BOUNDARY_SIGN(ret, 14, meta.prot.wpe_e1a.PSP_COEF48.bits.PSP_COEF48,
                      -4096, 4096);
  CHECK_BOUNDARY_SIGN(ret, 14, meta.prot.wpe_e1a.PSP_COEF48.bits.PSP_COEF49,
                      -4096, 4096);
  CHECK_BOUNDARY_SIGN(ret, 14, meta.prot.wpe_e1a.PSP_COEF50.bits.PSP_COEF50,
                      -4096, 4096);
  CHECK_BOUNDARY_SIGN(ret, 14, meta.prot.wpe_e1a.PSP_COEF50.bits.PSP_COEF51,
                      -4096, 4096);
  CHECK_BOUNDARY_SIGN(ret, 14, meta.prot.wpe_e1a.PSP_COEF52.bits.PSP_COEF52,
                      -4096, 4096);
  CHECK_BOUNDARY_SIGN(ret, 14, meta.prot.wpe_e1a.PSP_COEF52.bits.PSP_COEF53,
                      -4096, 4096);
  CHECK_BOUNDARY_SIGN(ret, 14, meta.prot.wpe_e1a.PSP_COEF54.bits.PSP_COEF54,
                      -4096, 4096);
  CHECK_BOUNDARY_SIGN(ret, 14, meta.prot.wpe_e1a.PSP_COEF54.bits.PSP_COEF55,
                      -4096, 4096);
  CHECK_BOUNDARY_SIGN(ret, 14, meta.prot.wpe_e1a.PSP_COEF56.bits.PSP_COEF56,
                      -4096, 4096);
  CHECK_BOUNDARY_SIGN(ret, 14, meta.prot.wpe_e1a.PSP_COEF56.bits.PSP_COEF57,
                      -4096, 4096);
  CHECK_BOUNDARY_SIGN(ret, 14, meta.prot.wpe_e1a.PSP_COEF58.bits.PSP_COEF58,
                      -4096, 4096);
  CHECK_BOUNDARY_SIGN(ret, 14, meta.prot.wpe_e1a.PSP_COEF58.bits.PSP_COEF59,
                      -4096, 4096);
  CHECK_BOUNDARY_SIGN(ret, 14, meta.prot.wpe_e1a.PSP_COEF60.bits.PSP_COEF60,
                      -4096, 4096);
  CHECK_BOUNDARY_SIGN(ret, 14, meta.prot.wpe_e1a.PSP_COEF60.bits.PSP_COEF61,
                      -4096, 4096);
  CHECK_BOUNDARY_SIGN(ret, 14, meta.prot.wpe_e1a.PSP_COEF62.bits.PSP_COEF62,
                      -4096, 4096);
  CHECK_BOUNDARY_SIGN(ret, 14, meta.prot.wpe_e1a.PSP_COEF62.bits.PSP_COEF63,
                      -4096, 4096);
  CHECK_BOUNDARY_SIGN(ret, 14, meta.prot.wpe_e1a.PSP_COEF64.bits.PSP_COEF64,
                      -4096, 4096);
  CHECK_BOUNDARY_SIGN(ret, 14, meta.prot.wpe_e1b.PSP_COEF0.bits.PSP_COEF0,
                      -4096, 4096);
  CHECK_BOUNDARY_SIGN(ret, 14, meta.prot.wpe_e1b.PSP_COEF0.bits.PSP_COEF1,
                      -4096, 4096);
  CHECK_BOUNDARY_SIGN(ret, 14, meta.prot.wpe_e1b.PSP_COEF2.bits.PSP_COEF2,
                      -4096, 4096);
  CHECK_BOUNDARY_SIGN(ret, 14, meta.prot.wpe_e1b.PSP_COEF2.bits.PSP_COEF3,
                      -4096, 4096);
  CHECK_BOUNDARY_SIGN(ret, 14, meta.prot.wpe_e1b.PSP_COEF4.bits.PSP_COEF4,
                      -4096, 4096);
  CHECK_BOUNDARY_SIGN(ret, 14, meta.prot.wpe_e1b.PSP_COEF4.bits.PSP_COEF5,
                      -4096, 4096);
  CHECK_BOUNDARY_SIGN(ret, 14, meta.prot.wpe_e1b.PSP_COEF6.bits.PSP_COEF6,
                      -4096, 4096);
  CHECK_BOUNDARY_SIGN(ret, 14, meta.prot.wpe_e1b.PSP_COEF6.bits.PSP_COEF7,
                      -4096, 4096);
  CHECK_BOUNDARY_SIGN(ret, 14, meta.prot.wpe_e1b.PSP_COEF8.bits.PSP_COEF8,
                      -4096, 4096);
  CHECK_BOUNDARY_SIGN(ret, 14, meta.prot.wpe_e1b.PSP_COEF8.bits.PSP_COEF9,
                      -4096, 4096);
  CHECK_BOUNDARY_SIGN(ret, 14, meta.prot.wpe_e1b.PSP_COEF10.bits.PSP_COEF10,
                      -4096, 4096);
  CHECK_BOUNDARY_SIGN(ret, 14, meta.prot.wpe_e1b.PSP_COEF10.bits.PSP_COEF11,
                      -4096, 4096);
  CHECK_BOUNDARY_SIGN(ret, 14, meta.prot.wpe_e1b.PSP_COEF12.bits.PSP_COEF12,
                      -4096, 4096);
  CHECK_BOUNDARY_SIGN(ret, 14, meta.prot.wpe_e1b.PSP_COEF12.bits.PSP_COEF13,
                      -4096, 4096);
  CHECK_BOUNDARY_SIGN(ret, 14, meta.prot.wpe_e1b.PSP_COEF14.bits.PSP_COEF14,
                      -4096, 4096);
  CHECK_BOUNDARY_SIGN(ret, 14, meta.prot.wpe_e1b.PSP_COEF14.bits.PSP_COEF15,
                      -4096, 4096);
  CHECK_BOUNDARY_SIGN(ret, 14, meta.prot.wpe_e1b.PSP_COEF16.bits.PSP_COEF16,
                      -4096, 4096);
  CHECK_BOUNDARY_SIGN(ret, 14, meta.prot.wpe_e1b.PSP_COEF16.bits.PSP_COEF17,
                      -4096, 4096);
  CHECK_BOUNDARY_SIGN(ret, 14, meta.prot.wpe_e1b.PSP_COEF18.bits.PSP_COEF18,
                      -4096, 4096);
  CHECK_BOUNDARY_SIGN(ret, 14, meta.prot.wpe_e1b.PSP_COEF18.bits.PSP_COEF19,
                      -4096, 4096);
  CHECK_BOUNDARY_SIGN(ret, 14, meta.prot.wpe_e1b.PSP_COEF20.bits.PSP_COEF20,
                      -4096, 4096);
  CHECK_BOUNDARY_SIGN(ret, 14, meta.prot.wpe_e1b.PSP_COEF20.bits.PSP_COEF21,
                      -4096, 4096);
  CHECK_BOUNDARY_SIGN(ret, 14, meta.prot.wpe_e1b.PSP_COEF22.bits.PSP_COEF22,
                      -4096, 4096);
  CHECK_BOUNDARY_SIGN(ret, 14, meta.prot.wpe_e1b.PSP_COEF22.bits.PSP_COEF23,
                      -4096, 4096);
  CHECK_BOUNDARY_SIGN(ret, 14, meta.prot.wpe_e1b.PSP_COEF24.bits.PSP_COEF24,
                      -4096, 4096);
  CHECK_BOUNDARY_SIGN(ret, 14, meta.prot.wpe_e1b.PSP_COEF24.bits.PSP_COEF25,
                      -4096, 4096);
  CHECK_BOUNDARY_SIGN(ret, 14, meta.prot.wpe_e1b.PSP_COEF26.bits.PSP_COEF26,
                      -4096, 4096);
  CHECK_BOUNDARY_SIGN(ret, 14, meta.prot.wpe_e1b.PSP_COEF26.bits.PSP_COEF27,
                      -4096, 4096);
  CHECK_BOUNDARY_SIGN(ret, 14, meta.prot.wpe_e1b.PSP_COEF28.bits.PSP_COEF28,
                      -4096, 4096);
  CHECK_BOUNDARY_SIGN(ret, 14, meta.prot.wpe_e1b.PSP_COEF28.bits.PSP_COEF29,
                      -4096, 4096);
  CHECK_BOUNDARY_SIGN(ret, 14, meta.prot.wpe_e1b.PSP_COEF30.bits.PSP_COEF30,
                      -4096, 4096);
  CHECK_BOUNDARY_SIGN(ret, 14, meta.prot.wpe_e1b.PSP_COEF30.bits.PSP_COEF31,
                      -4096, 4096);
  CHECK_BOUNDARY_SIGN(ret, 14, meta.prot.wpe_e1b.PSP_COEF32.bits.PSP_COEF32,
                      -4096, 4096);
  CHECK_BOUNDARY_SIGN(ret, 14, meta.prot.wpe_e1b.PSP_COEF32.bits.PSP_COEF33,
                      -4096, 4096);
  CHECK_BOUNDARY_SIGN(ret, 14, meta.prot.wpe_e1b.PSP_COEF34.bits.PSP_COEF34,
                      -4096, 4096);
  CHECK_BOUNDARY_SIGN(ret, 14, meta.prot.wpe_e1b.PSP_COEF34.bits.PSP_COEF35,
                      -4096, 4096);
  CHECK_BOUNDARY_SIGN(ret, 14, meta.prot.wpe_e1b.PSP_COEF36.bits.PSP_COEF36,
                      -4096, 4096);
  CHECK_BOUNDARY_SIGN(ret, 14, meta.prot.wpe_e1b.PSP_COEF36.bits.PSP_COEF37,
                      -4096, 4096);
  CHECK_BOUNDARY_SIGN(ret, 14, meta.prot.wpe_e1b.PSP_COEF38.bits.PSP_COEF38,
                      -4096, 4096);
  CHECK_BOUNDARY_SIGN(ret, 14, meta.prot.wpe_e1b.PSP_COEF38.bits.PSP_COEF39,
                      -4096, 4096);
  CHECK_BOUNDARY_SIGN(ret, 14, meta.prot.wpe_e1b.PSP_COEF40.bits.PSP_COEF40,
                      -4096, 4096);
  CHECK_BOUNDARY_SIGN(ret, 14, meta.prot.wpe_e1b.PSP_COEF40.bits.PSP_COEF41,
                      -4096, 4096);
  CHECK_BOUNDARY_SIGN(ret, 14, meta.prot.wpe_e1b.PSP_COEF42.bits.PSP_COEF42,
                      -4096, 4096);
  CHECK_BOUNDARY_SIGN(ret, 14, meta.prot.wpe_e1b.PSP_COEF42.bits.PSP_COEF43,
                      -4096, 4096);
  CHECK_BOUNDARY_SIGN(ret, 14, meta.prot.wpe_e1b.PSP_COEF44.bits.PSP_COEF44,
                      -4096, 4096);
  CHECK_BOUNDARY_SIGN(ret, 14, meta.prot.wpe_e1b.PSP_COEF44.bits.PSP_COEF45,
                      -4096, 4096);
  CHECK_BOUNDARY_SIGN(ret, 14, meta.prot.wpe_e1b.PSP_COEF46.bits.PSP_COEF46,
                      -4096, 4096);
  CHECK_BOUNDARY_SIGN(ret, 14, meta.prot.wpe_e1b.PSP_COEF46.bits.PSP_COEF47,
                      -4096, 4096);
  CHECK_BOUNDARY_SIGN(ret, 14, meta.prot.wpe_e1b.PSP_COEF48.bits.PSP_COEF48,
                      -4096, 4096);
  CHECK_BOUNDARY_SIGN(ret, 14, meta.prot.wpe_e1b.PSP_COEF48.bits.PSP_COEF49,
                      -4096, 4096);
  CHECK_BOUNDARY_SIGN(ret, 14, meta.prot.wpe_e1b.PSP_COEF50.bits.PSP_COEF50,
                      -4096, 4096);
  CHECK_BOUNDARY_SIGN(ret, 14, meta.prot.wpe_e1b.PSP_COEF50.bits.PSP_COEF51,
                      -4096, 4096);
  CHECK_BOUNDARY_SIGN(ret, 14, meta.prot.wpe_e1b.PSP_COEF52.bits.PSP_COEF52,
                      -4096, 4096);
  CHECK_BOUNDARY_SIGN(ret, 14, meta.prot.wpe_e1b.PSP_COEF52.bits.PSP_COEF53,
                      -4096, 4096);
  CHECK_BOUNDARY_SIGN(ret, 14, meta.prot.wpe_e1b.PSP_COEF54.bits.PSP_COEF54,
                      -4096, 4096);
  CHECK_BOUNDARY_SIGN(ret, 14, meta.prot.wpe_e1b.PSP_COEF54.bits.PSP_COEF55,
                      -4096, 4096);
  CHECK_BOUNDARY_SIGN(ret, 14, meta.prot.wpe_e1b.PSP_COEF56.bits.PSP_COEF56,
                      -4096, 4096);
  CHECK_BOUNDARY_SIGN(ret, 14, meta.prot.wpe_e1b.PSP_COEF56.bits.PSP_COEF57,
                      -4096, 4096);
  CHECK_BOUNDARY_SIGN(ret, 14, meta.prot.wpe_e1b.PSP_COEF58.bits.PSP_COEF58,
                      -4096, 4096);
  CHECK_BOUNDARY_SIGN(ret, 14, meta.prot.wpe_e1b.PSP_COEF58.bits.PSP_COEF59,
                      -4096, 4096);
  CHECK_BOUNDARY_SIGN(ret, 14, meta.prot.wpe_e1b.PSP_COEF60.bits.PSP_COEF60,
                      -4096, 4096);
  CHECK_BOUNDARY_SIGN(ret, 14, meta.prot.wpe_e1b.PSP_COEF60.bits.PSP_COEF61,
                      -4096, 4096);
  CHECK_BOUNDARY_SIGN(ret, 14, meta.prot.wpe_e1b.PSP_COEF62.bits.PSP_COEF62,
                      -4096, 4096);
  CHECK_BOUNDARY_SIGN(ret, 14, meta.prot.wpe_e1b.PSP_COEF62.bits.PSP_COEF63,
                      -4096, 4096);
  CHECK_BOUNDARY_SIGN(ret, 14, meta.prot.wpe_e1b.PSP_COEF64.bits.PSP_COEF64,
                      -4096, 4096);
  CHECK_BOUNDARY_SIGN(ret, 14, meta.prot.wpe_e1c.PSP_COEF0.bits.PSP_COEF0,
                      -4096, 4096);
  CHECK_BOUNDARY_SIGN(ret, 14, meta.prot.wpe_e1c.PSP_COEF0.bits.PSP_COEF1,
                      -4096, 4096);
  CHECK_BOUNDARY_SIGN(ret, 14, meta.prot.wpe_e1c.PSP_COEF2.bits.PSP_COEF2,
                      -4096, 4096);
  CHECK_BOUNDARY_SIGN(ret, 14, meta.prot.wpe_e1c.PSP_COEF2.bits.PSP_COEF3,
                      -4096, 4096);
  CHECK_BOUNDARY_SIGN(ret, 14, meta.prot.wpe_e1c.PSP_COEF4.bits.PSP_COEF4,
                      -4096, 4096);
  CHECK_BOUNDARY_SIGN(ret, 14, meta.prot.wpe_e1c.PSP_COEF4.bits.PSP_COEF5,
                      -4096, 4096);
  CHECK_BOUNDARY_SIGN(ret, 14, meta.prot.wpe_e1c.PSP_COEF6.bits.PSP_COEF6,
                      -4096, 4096);
  CHECK_BOUNDARY_SIGN(ret, 14, meta.prot.wpe_e1c.PSP_COEF6.bits.PSP_COEF7,
                      -4096, 4096);
  CHECK_BOUNDARY_SIGN(ret, 14, meta.prot.wpe_e1c.PSP_COEF8.bits.PSP_COEF8,
                      -4096, 4096);
  CHECK_BOUNDARY_SIGN(ret, 14, meta.prot.wpe_e1c.PSP_COEF8.bits.PSP_COEF9,
                      -4096, 4096);
  CHECK_BOUNDARY_SIGN(ret, 14, meta.prot.wpe_e1c.PSP_COEF10.bits.PSP_COEF10,
                      -4096, 4096);
  CHECK_BOUNDARY_SIGN(ret, 14, meta.prot.wpe_e1c.PSP_COEF10.bits.PSP_COEF11,
                      -4096, 4096);
  CHECK_BOUNDARY_SIGN(ret, 14, meta.prot.wpe_e1c.PSP_COEF12.bits.PSP_COEF12,
                      -4096, 4096);
  CHECK_BOUNDARY_SIGN(ret, 14, meta.prot.wpe_e1c.PSP_COEF12.bits.PSP_COEF13,
                      -4096, 4096);
  CHECK_BOUNDARY_SIGN(ret, 14, meta.prot.wpe_e1c.PSP_COEF14.bits.PSP_COEF14,
                      -4096, 4096);
  CHECK_BOUNDARY_SIGN(ret, 14, meta.prot.wpe_e1c.PSP_COEF14.bits.PSP_COEF15,
                      -4096, 4096);
  CHECK_BOUNDARY_SIGN(ret, 14, meta.prot.wpe_e1c.PSP_COEF16.bits.PSP_COEF16,
                      -4096, 4096);
  CHECK_BOUNDARY_SIGN(ret, 14, meta.prot.wpe_e1c.PSP_COEF16.bits.PSP_COEF17,
                      -4096, 4096);
  CHECK_BOUNDARY_SIGN(ret, 14, meta.prot.wpe_e1c.PSP_COEF18.bits.PSP_COEF18,
                      -4096, 4096);
  CHECK_BOUNDARY_SIGN(ret, 14, meta.prot.wpe_e1c.PSP_COEF18.bits.PSP_COEF19,
                      -4096, 4096);
  CHECK_BOUNDARY_SIGN(ret, 14, meta.prot.wpe_e1c.PSP_COEF20.bits.PSP_COEF20,
                      -4096, 4096);
  CHECK_BOUNDARY_SIGN(ret, 14, meta.prot.wpe_e1c.PSP_COEF20.bits.PSP_COEF21,
                      -4096, 4096);
  CHECK_BOUNDARY_SIGN(ret, 14, meta.prot.wpe_e1c.PSP_COEF22.bits.PSP_COEF22,
                      -4096, 4096);
  CHECK_BOUNDARY_SIGN(ret, 14, meta.prot.wpe_e1c.PSP_COEF22.bits.PSP_COEF23,
                      -4096, 4096);
  CHECK_BOUNDARY_SIGN(ret, 14, meta.prot.wpe_e1c.PSP_COEF24.bits.PSP_COEF24,
                      -4096, 4096);
  CHECK_BOUNDARY_SIGN(ret, 14, meta.prot.wpe_e1c.PSP_COEF24.bits.PSP_COEF25,
                      -4096, 4096);
  CHECK_BOUNDARY_SIGN(ret, 14, meta.prot.wpe_e1c.PSP_COEF26.bits.PSP_COEF26,
                      -4096, 4096);
  CHECK_BOUNDARY_SIGN(ret, 14, meta.prot.wpe_e1c.PSP_COEF26.bits.PSP_COEF27,
                      -4096, 4096);
  CHECK_BOUNDARY_SIGN(ret, 14, meta.prot.wpe_e1c.PSP_COEF28.bits.PSP_COEF28,
                      -4096, 4096);
  CHECK_BOUNDARY_SIGN(ret, 14, meta.prot.wpe_e1c.PSP_COEF28.bits.PSP_COEF29,
                      -4096, 4096);
  CHECK_BOUNDARY_SIGN(ret, 14, meta.prot.wpe_e1c.PSP_COEF30.bits.PSP_COEF30,
                      -4096, 4096);
  CHECK_BOUNDARY_SIGN(ret, 14, meta.prot.wpe_e1c.PSP_COEF30.bits.PSP_COEF31,
                      -4096, 4096);
  CHECK_BOUNDARY_SIGN(ret, 14, meta.prot.wpe_e1c.PSP_COEF32.bits.PSP_COEF32,
                      -4096, 4096);
  CHECK_BOUNDARY_SIGN(ret, 14, meta.prot.wpe_e1c.PSP_COEF32.bits.PSP_COEF33,
                      -4096, 4096);
  CHECK_BOUNDARY_SIGN(ret, 14, meta.prot.wpe_e1c.PSP_COEF34.bits.PSP_COEF34,
                      -4096, 4096);
  CHECK_BOUNDARY_SIGN(ret, 14, meta.prot.wpe_e1c.PSP_COEF34.bits.PSP_COEF35,
                      -4096, 4096);
  CHECK_BOUNDARY_SIGN(ret, 14, meta.prot.wpe_e1c.PSP_COEF36.bits.PSP_COEF36,
                      -4096, 4096);
  CHECK_BOUNDARY_SIGN(ret, 14, meta.prot.wpe_e1c.PSP_COEF36.bits.PSP_COEF37,
                      -4096, 4096);
  CHECK_BOUNDARY_SIGN(ret, 14, meta.prot.wpe_e1c.PSP_COEF38.bits.PSP_COEF38,
                      -4096, 4096);
  CHECK_BOUNDARY_SIGN(ret, 14, meta.prot.wpe_e1c.PSP_COEF38.bits.PSP_COEF39,
                      -4096, 4096);
  CHECK_BOUNDARY_SIGN(ret, 14, meta.prot.wpe_e1c.PSP_COEF40.bits.PSP_COEF40,
                      -4096, 4096);
  CHECK_BOUNDARY_SIGN(ret, 14, meta.prot.wpe_e1c.PSP_COEF40.bits.PSP_COEF41,
                      -4096, 4096);
  CHECK_BOUNDARY_SIGN(ret, 14, meta.prot.wpe_e1c.PSP_COEF42.bits.PSP_COEF42,
                      -4096, 4096);
  CHECK_BOUNDARY_SIGN(ret, 14, meta.prot.wpe_e1c.PSP_COEF42.bits.PSP_COEF43,
                      -4096, 4096);
  CHECK_BOUNDARY_SIGN(ret, 14, meta.prot.wpe_e1c.PSP_COEF44.bits.PSP_COEF44,
                      -4096, 4096);
  CHECK_BOUNDARY_SIGN(ret, 14, meta.prot.wpe_e1c.PSP_COEF44.bits.PSP_COEF45,
                      -4096, 4096);
  CHECK_BOUNDARY_SIGN(ret, 14, meta.prot.wpe_e1c.PSP_COEF46.bits.PSP_COEF46,
                      -4096, 4096);
  CHECK_BOUNDARY_SIGN(ret, 14, meta.prot.wpe_e1c.PSP_COEF46.bits.PSP_COEF47,
                      -4096, 4096);
  CHECK_BOUNDARY_SIGN(ret, 14, meta.prot.wpe_e1c.PSP_COEF48.bits.PSP_COEF48,
                      -4096, 4096);
  CHECK_BOUNDARY_SIGN(ret, 14, meta.prot.wpe_e1c.PSP_COEF48.bits.PSP_COEF49,
                      -4096, 4096);
  CHECK_BOUNDARY_SIGN(ret, 14, meta.prot.wpe_e1c.PSP_COEF50.bits.PSP_COEF50,
                      -4096, 4096);
  CHECK_BOUNDARY_SIGN(ret, 14, meta.prot.wpe_e1c.PSP_COEF50.bits.PSP_COEF51,
                      -4096, 4096);
  CHECK_BOUNDARY_SIGN(ret, 14, meta.prot.wpe_e1c.PSP_COEF52.bits.PSP_COEF52,
                      -4096, 4096);
  CHECK_BOUNDARY_SIGN(ret, 14, meta.prot.wpe_e1c.PSP_COEF52.bits.PSP_COEF53,
                      -4096, 4096);
  CHECK_BOUNDARY_SIGN(ret, 14, meta.prot.wpe_e1c.PSP_COEF54.bits.PSP_COEF54,
                      -4096, 4096);
  CHECK_BOUNDARY_SIGN(ret, 14, meta.prot.wpe_e1c.PSP_COEF54.bits.PSP_COEF55,
                      -4096, 4096);
  CHECK_BOUNDARY_SIGN(ret, 14, meta.prot.wpe_e1c.PSP_COEF56.bits.PSP_COEF56,
                      -4096, 4096);
  CHECK_BOUNDARY_SIGN(ret, 14, meta.prot.wpe_e1c.PSP_COEF56.bits.PSP_COEF57,
                      -4096, 4096);
  CHECK_BOUNDARY_SIGN(ret, 14, meta.prot.wpe_e1c.PSP_COEF58.bits.PSP_COEF58,
                      -4096, 4096);
  CHECK_BOUNDARY_SIGN(ret, 14, meta.prot.wpe_e1c.PSP_COEF58.bits.PSP_COEF59,
                      -4096, 4096);
  CHECK_BOUNDARY_SIGN(ret, 14, meta.prot.wpe_e1c.PSP_COEF60.bits.PSP_COEF60,
                      -4096, 4096);
  CHECK_BOUNDARY_SIGN(ret, 14, meta.prot.wpe_e1c.PSP_COEF60.bits.PSP_COEF61,
                      -4096, 4096);
  CHECK_BOUNDARY_SIGN(ret, 14, meta.prot.wpe_e1c.PSP_COEF62.bits.PSP_COEF62,
                      -4096, 4096);
  CHECK_BOUNDARY_SIGN(ret, 14, meta.prot.wpe_e1c.PSP_COEF62.bits.PSP_COEF63,
                      -4096, 4096);
  CHECK_BOUNDARY_SIGN(ret, 14, meta.prot.wpe_e1c.PSP_COEF64.bits.PSP_COEF64,
                      -4096, 4096);

  return ret;
}

#endif  // AAA_ISPHAL_TESTISP_ISPHAL_GTEST_MT6886_CHECKRULE_REG_H_
