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

// meta buffer
#include <camsys/mtk_cam_metabuf.h>
#include <imgsys/mtk_img_metabuf.h>

#include <EFeature_string.h>
#include <EStage_string.h>

// HalIsp
#include <getDefault.h>
#include <TuningCacheMgr.h>
#include <mtkcam-interfaces/isphal/IHalISPAdapter.h>
#include <isphal/TuningParam.h>

// dynamic algo
#include <cpu_ltm_algo_ctrl.h>

// metadata helper
#include <metadata_helper/MetadataHelper.h>

// MW
#include <mtkcam-interfaces/utils/metadata/client/mtk_metadata_tag.h>
#include <mtkcam-interfaces/utils/metadata/hal/mtk_platform_metadata_tag.h>

// exif
#include <dbg_aaa_param.h>
#include <dbg_isp_param.h>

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

void fillFake3AData(struct mtk_cam_uapi_meta_raw_stats_cfg* meta_p1) {
  struct mtk_cam_uapi_meta_raw_stats_cfg fake_3a_meta_p1;;
  FILE* pFake3A;
  char* outName = "/data/vendor/camera_dump/fake_3a_p1.meta";
  pFake3A = fopen(outName, "rb");
  if (pFake3A != NULL) {
    if (fread(&fake_3a_meta_p1, sizeof(struct mtk_cam_uapi_meta_raw_stats_cfg),
              1, pFake3A) != 1) {
      printf("[ERROR] fread for p1 tuning fail. (addr:%p, size:%lu)",
              &fake_3a_meta_p1, sizeof(struct mtk_cam_uapi_meta_raw_stats_cfg));
    }
    fclose(pFake3A);
  } else {
    printf("can not fopen p1 meta for fake 3a");
  }

  meta_p1->ae_awb_enable = fake_3a_meta_p1.ae_awb_enable;
  meta_p1->af_enable = fake_3a_meta_p1.af_enable;
  meta_p1->flk_enable = fake_3a_meta_p1.flk_enable;
  meta_p1->tsf_enable = fake_3a_meta_p1.tsf_enable;
  meta_p1->wb_enable = fake_3a_meta_p1.wb_enable;
  memcpy(&(meta_p1->ae_param), &(fake_3a_meta_p1.ae_param),
         sizeof(meta_p1->ae_param));
  memcpy(&(meta_p1->flk_param), &(fake_3a_meta_p1.flk_param),
         sizeof(meta_p1->flk_param));
  memcpy(&(meta_p1->tsf_param), &(fake_3a_meta_p1.tsf_param),
         sizeof(meta_p1->tsf_param));
  meta_p1->awb_param = fake_3a_meta_p1.awb_param;
  meta_p1->wb_param = fake_3a_meta_p1.wb_param;
  meta_p1->af_param = fake_3a_meta_p1.af_param;
  meta_p1->prot.awb_param.rot_cos = fake_3a_meta_p1.prot.awb_param.rot_cos;
  meta_p1->prot.awb_param.rot_sin = fake_3a_meta_p1.prot.awb_param.rot_sin;
  meta_p1->prot.lsc_param = fake_3a_meta_p1.prot.lsc_param;
  meta_p1->prot.lsc_r1 = fake_3a_meta_p1.prot.lsc_r1;
  meta_p1->prot.lsc_enable = fake_3a_meta_p1.prot.lsc_enable;
  meta_p1->prot.slk_param = fake_3a_meta_p1.prot.slk_param;
  meta_p1->prot.tsfs_r1 = fake_3a_meta_p1.prot.tsfs_r1;
  // CAC Meta (No CAC)
  // meta_p1->prot.cac_param = fake_3a_meta_p1.prot.cac_param;
  // meta_p1->prot.cac_r1 = fake_3a_meta_p1.prot.cac_r1;

  // LTMS & LTM Meta
  meta_p1->prot.ltms_param = fake_3a_meta_p1.prot.ltms_param;
  meta_p1->prot.ltms_r1 = fake_3a_meta_p1.prot.ltms_r1;
  meta_p1->prot.ltm_r1 = fake_3a_meta_p1.prot.ltm_r1;
  meta_p1->prot.tcy_r2 = fake_3a_meta_p1.prot.tcy_r2;
}

void getSlkDefaultSetting(uint32_t u4Wd,
                          uint32_t u4Ht,
                          mtk_cam_uapi_meta_raw_stats_cfg* meta_p1) {
  uint32_t u4Rx = 0, u4Ry = 0, u4R = 0;
  u4Rx = u4Wd / 2;
  u4Ry = u4Ht / 2;
  u4R = ((u4Rx + u4Ry) * 1448) >> 11;

  auto& slk_param = meta_p1->prot.slk_param;

  slk_param.center_x = u4Rx;
  slk_param.center_y = u4Ry;
  slk_param.radius_0 = u4R * 3 / 10;
  slk_param.radius_1 = u4R * 6 / 10;
  slk_param.radius_2 = u4R * 8 / 10;

  slk_param.gain0 = 0;
  slk_param.gain1 = 64;
  slk_param.gain2 = 128;
  slk_param.gain3 = 192;
  slk_param.gain4 = 255;

  printf(
      "[%s] u4Wd(%d), u4Ht(%d), meta_p1(%p), "
      "u4Rx(%d), u4Ry(%d), u4R(%d)\n",
      __FUNCTION__, u4Wd, u4Ht, meta_p1, u4Rx, u4Ry, u4R);
  printf(
      "[%s] slk_param: center_x(%d), center_y(%d), "
      "radius_0(%d), radius_1(%d), radius_2(%d), "
      "gain0(%d), gain1(%d), gain2(%d), gain3(%d), gain4(%d), ",
      __FUNCTION__, slk_param.center_x, slk_param.center_y, slk_param.radius_0,
      slk_param.radius_1, slk_param.radius_2, slk_param.gain0, slk_param.gain1,
      slk_param.gain2, slk_param.gain3, slk_param.gain4);

  return;
}

void getCropDefaultSetting(uint32_t i4TgWidth,
                           uint32_t i4TgHeight,
                           mtk_img_uapi_meta_raw_stats_cfg& meta_tuning_p2) {
  auto& drzs8t_crop_param = meta_tuning_p2.prot.drzs8t_crop_param;

  drzs8t_crop_param.input_width = i4TgWidth;
  drzs8t_crop_param.input_height = i4TgHeight;
  drzs8t_crop_param.output_width = i4TgWidth;
  drzs8t_crop_param.output_height = i4TgHeight;
  drzs8t_crop_param.start_ofst_x = 0;
  drzs8t_crop_param.start_ofst_y = 0;

  printf(
      "[%s] drzs8t: input_width(%d), input_height(%d), output_width(%d), "
      "output_height(%d), start_ofst_x(%d), start_ofst_y(%d)\n",
      __FUNCTION__, drzs8t_crop_param.input_width,
      drzs8t_crop_param.input_height, drzs8t_crop_param.output_width,
      drzs8t_crop_param.output_height, drzs8t_crop_param.start_ofst_x,
      drzs8t_crop_param.start_ofst_y);

  return;
}

// LTM UT

void transformAlgo2MAXDiv(uint32_t u4LTM_CLIP_TH,
                          uint32_t& u4ALPHA_BASE,
                          uint32_t& u4ALPHA_BASE_SHIFT_BIT) {
  uint32_t ct_alpha_base_shift_bit;
  uint32_t tmp = (u4LTM_CLIP_TH + 512) >> 10;

  if (tmp > 0) {
    ct_alpha_base_shift_bit = 5;
    while (tmp != 0) {
      tmp = (tmp >> 1);
      ct_alpha_base_shift_bit++;
    }
  } else {
    ct_alpha_base_shift_bit = 0;
  }

  uint32_t ct_alpha_base;
  if (u4LTM_CLIP_TH != 0) {
    ct_alpha_base =
        ((1 << (10 + ct_alpha_base_shift_bit)) + (u4LTM_CLIP_TH >> 1)) /
        u4LTM_CLIP_TH;
  } else {
    ct_alpha_base = 1 << (10 + ct_alpha_base_shift_bit);
  }
  ct_alpha_base =
      (ct_alpha_base < 0) ? 0 : ((ct_alpha_base > 1023) ? 1023 : ct_alpha_base);

  u4ALPHA_BASE = ct_alpha_base;
  u4ALPHA_BASE_SHIFT_BIT = ct_alpha_base_shift_bit;
}

#define LTM_BLK_XNUM_MAX (12)
#define LTM_BLK_YNUM_MAX (9)
#define LTM_CURVE_BIN (33)
#define _33bin_ofs (LTM_BLK_XNUM_MAX * LTM_BLK_YNUM_MAX * (LTM_CURVE_BIN >> 1))

// #define MTK_CAM_UAPI_LTM_CURVE_SIZE_2 (1728)
// #define MTK_CAM_UAPI_LTM_CLP_SIZE_2 (108)

void transformAlgo2Curve(uint32_t algo_curve_mode,
                         uint32_t algo_blx_num_x,
                         uint32_t algo_blx_num_y,
                         uint32_t* pAlgoCurve,
                         REG_R_LTMTC_CURVE* pHWCurve,
                         REG_R_LTMTC_CLP* pHWClp) {
  uint32_t blk_num_x = algo_blx_num_x, blk_num_y = algo_blx_num_y;
  uint32_t blk_cnt, hw_curve_ofs, sw_curve_ofs;
  int x = 0, y = 0, k = 0;

  // Before initialization
  if ((blk_num_x == 0) || (blk_num_y == 0)) {
    blk_num_x = LTM_BLK_XNUM_MAX;
    blk_num_y = LTM_BLK_YNUM_MAX;
    printf("Not initialized, use default blk size(%dx%d)", blk_num_x, blk_num_y,
           _33bin_ofs);
  }

  printf("DBG: blk_num(%dx%d)", blk_num_x, blk_num_y);

  for (y = 0; y < blk_num_y; y++) {
    for (x = 0; x < blk_num_x; x++) {
      blk_cnt = (y * blk_num_x + x);
      hw_curve_ofs = blk_cnt * (LTM_CURVE_BIN >> 1);
      sw_curve_ofs = blk_cnt * LTM_CURVE_BIN;
      for (k = 0; k < (LTM_CURVE_BIN >> 1); k++) {
        pHWCurve[hw_curve_ofs + k].bits.LTMTC_TONECURVE_LUT_L =
            pAlgoCurve[sw_curve_ofs + (k << 1)];
        pHWCurve[hw_curve_ofs + k].bits.LTMTC_TONECURVE_LUT_H =
            pAlgoCurve[sw_curve_ofs + (k << 1) + 1];
      }
      if (algo_curve_mode) {
        pHWClp[blk_cnt].bits.LTMTC_TONECURVE_CLP =
            pAlgoCurve[sw_curve_ofs + (LTM_CURVE_BIN - 1)];
      } else {
        if (blk_cnt & 0x1)
          pHWCurve[_33bin_ofs + (blk_cnt >> 1)].bits.LTMTC_TONECURVE_LUT_H =
              pAlgoCurve[sw_curve_ofs + (LTM_CURVE_BIN - 1)];
        else
          pHWCurve[_33bin_ofs + (blk_cnt >> 1)].bits.LTMTC_TONECURVE_LUT_L =
              pAlgoCurve[sw_curve_ofs + (LTM_CURVE_BIN - 1)];
      }
    }
  }
}

void getLtmDefaultSetting(mtk_cam_uapi_meta_raw_stats_cfg* meta_p1) {
  int sen_id = 0;
  ltm_ltms_main_in algo_in = {0};
  ltm_ltms_main_out algo_out = {0};
  ltm_ltms_main_v2(sen_id, &algo_in, sizeof(algo_in), &algo_out,
                   sizeof(algo_out));
  printf(
      "[LTM_V2_Algo_OUT] "
      "ltm_curve_mode(%d) ltm_blk_y_num(%d) ltm_blk_x_num(%d) "
      "ltm_clipping_thd_sw(%d) ltm_clipping_thd_hw(%d) "
      "ltm_map_log_en(%d) ltm_wgt_log_en(%d) ltm_montran_map_type(%d) "
      "ltm_tran_map_type(%d) ltm_tran_wgt_type(%d) "
      "ltm_tran_wgt(%d) ltm_range_scl(%d) ltm_gain_th(%d) "
      "ltm_gamma_en(%d) ltm_global_clipping_thd(%d) "
      "shift_bit(%d) ltms_glbhist_int(%d) ltms_blkhist_lb(%d) "
      "ltms_blkhist_mb(%d) ltms_blkhist_ub(%d) "
      "ltms_blkhist_int1(%d) ltms_blkhist_int2(%d) ltms_clp_hlthd(%d) "
      "ltms_clp_startbin(%d) ltms_clp_lb(%d) "
      "ltms_clp_hb(%d)\n",
      algo_out.ltm_out.ltm_result.ltm_curve_mode,
      algo_out.ltm_out.ltm_result.ltm_blk_y_num,
      algo_out.ltm_out.ltm_result.ltm_blk_x_num,
      algo_out.ltm_out.ltm_result.ltm_clipping_thd_sw,
      algo_out.ltm_out.ltm_result.ltm_clipping_thd_hw,
      algo_out.ltm_out.ltm_result.ltm_map_log_en,
      algo_out.ltm_out.ltm_result.ltm_wgt_log_en,
      algo_out.ltm_out.ltm_result.ltm_montran_map_type,
      algo_out.ltm_out.ltm_result.ltm_tran_map_type,
      algo_out.ltm_out.ltm_result.ltm_tran_wgt_type,
      algo_out.ltm_out.ltm_result.ltm_tran_wgt,
      algo_out.ltm_out.ltm_result.ltm_range_scl,
      algo_out.ltm_out.ltm_result.ltm_gain_th,
      algo_out.ltm_out.ltm_result.ltm_gamma_en,
      algo_out.ltms_out.ltm_global_clipping_thd, algo_out.ltms_out.shift_bit,
      algo_out.ltms_out.ltms_glbhist_int, algo_out.ltms_out.ltms_blkhist_lb,
      algo_out.ltms_out.ltms_blkhist_mb, algo_out.ltms_out.ltms_blkhist_ub,
      algo_out.ltms_out.ltms_blkhist_int1, algo_out.ltms_out.ltms_blkhist_int2,
      algo_out.ltms_out.ltms_clp_hlthd, algo_out.ltms_out.ltms_clp_startbin,
      algo_out.ltms_out.ltms_clp_lb, algo_out.ltms_out.ltms_clp_hb);
  // SW Calculation
  {
    uint32_t CLIP_TH_ALPHA_BASE, CLIP_TH_ALPHA_BASE_SHIFT_BIT;
    transformAlgo2MAXDiv(algo_out.ltm_out.ltm_result.ltm_clipping_thd_sw,
                         CLIP_TH_ALPHA_BASE, CLIP_TH_ALPHA_BASE_SHIFT_BIT);
    meta_p1->prot.ltm_r1.LTM_MAX_DIV.bits.LTM_CLIP_TH_ALPHA_BASE =
        CLIP_TH_ALPHA_BASE;
    meta_p1->prot.ltm_r1.LTM_MAX_DIV.bits.LTM_CLIP_TH_ALPHA_BASE_SHIFT_BIT =
        CLIP_TH_ALPHA_BASE_SHIFT_BIT;
  }
  {
    uint32_t WGT_BSH;
    int32_t LTM_INPUT_BIT = 16, fake_ae_u4LE_Real_ISO = 0;
    if (fake_ae_u4LE_Real_ISO > 0) {
      LTM_INPUT_BIT = 22;
    }
    int32_t maxv_bit = 1;
    int32_t cv_bsh = 0;
    while (algo_out.ltm_out.ltm_result.ltm_clipping_thd_hw >= (1 << maxv_bit))
      maxv_bit++;
    cv_bsh = maxv_bit - 12;
    cv_bsh = (cv_bsh < 0) ? 0 : cv_bsh;
    if (algo_out.ltm_out.ltm_result.ltm_wgt_log_en) {
      WGT_BSH = LTM_INPUT_BIT - 12;
    } else {
      WGT_BSH = cv_bsh;
    }
    meta_p1->prot.ltm_r1.LTM_CLIP_TH.bits.LTM_WGT_BSH = WGT_BSH;

    meta_p1->prot.ltm_r1.LTM_CVNODE_GRP0.bits.LTM_CVNODE_0 =
        static_cast<int>(pow(static_cast<double>(0) / 32.0, 2.2) *
                             algo_out.ltm_out.ltm_result.ltm_clipping_thd_hw /
                             static_cast<double>(1 << cv_bsh) +
                         0.5);
    meta_p1->prot.ltm_r1.LTM_CVNODE_GRP0.bits.LTM_CVNODE_1 =
        static_cast<int>(pow(static_cast<double>(1) / 32.0, 2.2) *
                             algo_out.ltm_out.ltm_result.ltm_clipping_thd_hw /
                             static_cast<double>(1 << cv_bsh) +
                         0.5);
    meta_p1->prot.ltm_r1.LTM_CVNODE_GRP1.bits.LTM_CVNODE_2 =
        static_cast<int>(pow(static_cast<double>(2) / 32.0, 2.2) *
                             algo_out.ltm_out.ltm_result.ltm_clipping_thd_hw /
                             static_cast<double>(1 << cv_bsh) +
                         0.5);
    meta_p1->prot.ltm_r1.LTM_CVNODE_GRP1.bits.LTM_CVNODE_3 =
        static_cast<int>(pow(static_cast<double>(3) / 32.0, 2.2) *
                             algo_out.ltm_out.ltm_result.ltm_clipping_thd_hw /
                             static_cast<double>(1 << cv_bsh) +
                         0.5);
    meta_p1->prot.ltm_r1.LTM_CVNODE_GRP2.bits.LTM_CVNODE_4 =
        static_cast<int>(pow(static_cast<double>(4) / 32.0, 2.2) *
                             algo_out.ltm_out.ltm_result.ltm_clipping_thd_hw /
                             static_cast<double>(1 << cv_bsh) +
                         0.5);
    meta_p1->prot.ltm_r1.LTM_CVNODE_GRP2.bits.LTM_CVNODE_5 =
        static_cast<int>(pow(static_cast<double>(5) / 32.0, 2.2) *
                             algo_out.ltm_out.ltm_result.ltm_clipping_thd_hw /
                             static_cast<double>(1 << cv_bsh) +
                         0.5);
    meta_p1->prot.ltm_r1.LTM_CVNODE_GRP3.bits.LTM_CVNODE_6 =
        static_cast<int>(pow(static_cast<double>(6) / 32.0, 2.2) *
                             algo_out.ltm_out.ltm_result.ltm_clipping_thd_hw /
                             static_cast<double>(1 << cv_bsh) +
                         0.5);
    meta_p1->prot.ltm_r1.LTM_CVNODE_GRP3.bits.LTM_CVNODE_7 =
        static_cast<int>(pow(static_cast<double>(7) / 32.0, 2.2) *
                             algo_out.ltm_out.ltm_result.ltm_clipping_thd_hw /
                             static_cast<double>(1 << cv_bsh) +
                         0.5);
    meta_p1->prot.ltm_r1.LTM_CVNODE_GRP4.bits.LTM_CVNODE_8 =
        static_cast<int>(pow(static_cast<double>(8) / 32.0, 2.2) *
                             algo_out.ltm_out.ltm_result.ltm_clipping_thd_hw /
                             static_cast<double>(1 << cv_bsh) +
                         0.5);
    meta_p1->prot.ltm_r1.LTM_CVNODE_GRP4.bits.LTM_CVNODE_9 =
        static_cast<int>(pow(static_cast<double>(9) / 32.0, 2.2) *
                             algo_out.ltm_out.ltm_result.ltm_clipping_thd_hw /
                             static_cast<double>(1 << cv_bsh) +
                         0.5);
    meta_p1->prot.ltm_r1.LTM_CVNODE_GRP5.bits.LTM_CVNODE_10 =
        static_cast<int>(pow(static_cast<double>(10) / 32.0, 2.2) *
                             algo_out.ltm_out.ltm_result.ltm_clipping_thd_hw /
                             static_cast<double>(1 << cv_bsh) +
                         0.5);
    meta_p1->prot.ltm_r1.LTM_CVNODE_GRP5.bits.LTM_CVNODE_11 =
        static_cast<int>(pow(static_cast<double>(11) / 32.0, 2.2) *
                             algo_out.ltm_out.ltm_result.ltm_clipping_thd_hw /
                             static_cast<double>(1 << cv_bsh) +
                         0.5);
    meta_p1->prot.ltm_r1.LTM_CVNODE_GRP6.bits.LTM_CVNODE_12 =
        static_cast<int>(pow(static_cast<double>(12) / 32.0, 2.2) *
                             algo_out.ltm_out.ltm_result.ltm_clipping_thd_hw /
                             static_cast<double>(1 << cv_bsh) +
                         0.5);
    meta_p1->prot.ltm_r1.LTM_CVNODE_GRP6.bits.LTM_CVNODE_13 =
        static_cast<int>(pow(static_cast<double>(13) / 32.0, 2.2) *
                             algo_out.ltm_out.ltm_result.ltm_clipping_thd_hw /
                             static_cast<double>(1 << cv_bsh) +
                         0.5);
    meta_p1->prot.ltm_r1.LTM_CVNODE_GRP7.bits.LTM_CVNODE_14 =
        static_cast<int>(pow(static_cast<double>(14) / 32.0, 2.2) *
                             algo_out.ltm_out.ltm_result.ltm_clipping_thd_hw /
                             static_cast<double>(1 << cv_bsh) +
                         0.5);
    meta_p1->prot.ltm_r1.LTM_CVNODE_GRP7.bits.LTM_CVNODE_15 =
        static_cast<int>(pow(static_cast<double>(15) / 32.0, 2.2) *
                             algo_out.ltm_out.ltm_result.ltm_clipping_thd_hw /
                             static_cast<double>(1 << cv_bsh) +
                         0.5);
    meta_p1->prot.ltm_r1.LTM_CVNODE_GRP8.bits.LTM_CVNODE_16 =
        static_cast<int>(pow(static_cast<double>(16) / 32.0, 2.2) *
                             algo_out.ltm_out.ltm_result.ltm_clipping_thd_hw /
                             static_cast<double>(1 << cv_bsh) +
                         0.5);
    meta_p1->prot.ltm_r1.LTM_CVNODE_GRP8.bits.LTM_CVNODE_17 =
        static_cast<int>(pow(static_cast<double>(17) / 32.0, 2.2) *
                             algo_out.ltm_out.ltm_result.ltm_clipping_thd_hw /
                             static_cast<double>(1 << cv_bsh) +
                         0.5);
    meta_p1->prot.ltm_r1.LTM_CVNODE_GRP9.bits.LTM_CVNODE_18 =
        static_cast<int>(pow(static_cast<double>(18) / 32.0, 2.2) *
                             algo_out.ltm_out.ltm_result.ltm_clipping_thd_hw /
                             static_cast<double>(1 << cv_bsh) +
                         0.5);
    meta_p1->prot.ltm_r1.LTM_CVNODE_GRP9.bits.LTM_CVNODE_19 =
        static_cast<int>(pow(static_cast<double>(19) / 32.0, 2.2) *
                             algo_out.ltm_out.ltm_result.ltm_clipping_thd_hw /
                             static_cast<double>(1 << cv_bsh) +
                         0.5);
    meta_p1->prot.ltm_r1.LTM_CVNODE_GRP10.bits.LTM_CVNODE_20 =
        static_cast<int>(pow(static_cast<double>(20) / 32.0, 2.2) *
                             algo_out.ltm_out.ltm_result.ltm_clipping_thd_hw /
                             static_cast<double>(1 << cv_bsh) +
                         0.5);
    meta_p1->prot.ltm_r1.LTM_CVNODE_GRP10.bits.LTM_CVNODE_21 =
        static_cast<int>(pow(static_cast<double>(21) / 32.0, 2.2) *
                             algo_out.ltm_out.ltm_result.ltm_clipping_thd_hw /
                             static_cast<double>(1 << cv_bsh) +
                         0.5);
    meta_p1->prot.ltm_r1.LTM_CVNODE_GRP11.bits.LTM_CVNODE_22 =
        static_cast<int>(pow(static_cast<double>(22) / 32.0, 2.2) *
                             algo_out.ltm_out.ltm_result.ltm_clipping_thd_hw /
                             static_cast<double>(1 << cv_bsh) +
                         0.5);
    meta_p1->prot.ltm_r1.LTM_CVNODE_GRP11.bits.LTM_CVNODE_23 =
        static_cast<int>(pow(static_cast<double>(23) / 32.0, 2.2) *
                             algo_out.ltm_out.ltm_result.ltm_clipping_thd_hw /
                             static_cast<double>(1 << cv_bsh) +
                         0.5);
    meta_p1->prot.ltm_r1.LTM_CVNODE_GRP12.bits.LTM_CVNODE_24 =
        static_cast<int>(pow(static_cast<double>(24) / 32.0, 2.2) *
                             algo_out.ltm_out.ltm_result.ltm_clipping_thd_hw /
                             static_cast<double>(1 << cv_bsh) +
                         0.5);
    meta_p1->prot.ltm_r1.LTM_CVNODE_GRP12.bits.LTM_CVNODE_25 =
        static_cast<int>(pow(static_cast<double>(25) / 32.0, 2.2) *
                             algo_out.ltm_out.ltm_result.ltm_clipping_thd_hw /
                             static_cast<double>(1 << cv_bsh) +
                         0.5);
    meta_p1->prot.ltm_r1.LTM_CVNODE_GRP13.bits.LTM_CVNODE_26 =
        static_cast<int>(pow(static_cast<double>(26) / 32.0, 2.2) *
                             algo_out.ltm_out.ltm_result.ltm_clipping_thd_hw /
                             static_cast<double>(1 << cv_bsh) +
                         0.5);
    meta_p1->prot.ltm_r1.LTM_CVNODE_GRP13.bits.LTM_CVNODE_27 =
        static_cast<int>(pow(static_cast<double>(27) / 32.0, 2.2) *
                             algo_out.ltm_out.ltm_result.ltm_clipping_thd_hw /
                             static_cast<double>(1 << cv_bsh) +
                         0.5);
    meta_p1->prot.ltm_r1.LTM_CVNODE_GRP14.bits.LTM_CVNODE_28 =
        static_cast<int>(pow(static_cast<double>(28) / 32.0, 2.2) *
                             algo_out.ltm_out.ltm_result.ltm_clipping_thd_hw /
                             static_cast<double>(1 << cv_bsh) +
                         0.5);
    meta_p1->prot.ltm_r1.LTM_CVNODE_GRP14.bits.LTM_CVNODE_29 =
        static_cast<int>(pow(static_cast<double>(29) / 32.0, 2.2) *
                             algo_out.ltm_out.ltm_result.ltm_clipping_thd_hw /
                             static_cast<double>(1 << cv_bsh) +
                         0.5);
    meta_p1->prot.ltm_r1.LTM_CVNODE_GRP15.bits.LTM_CVNODE_30 =
        static_cast<int>(pow(static_cast<double>(30) / 32.0, 2.2) *
                             algo_out.ltm_out.ltm_result.ltm_clipping_thd_hw /
                             static_cast<double>(1 << cv_bsh) +
                         0.5);
    meta_p1->prot.ltm_r1.LTM_CVNODE_GRP15.bits.LTM_CVNODE_31 =
        static_cast<int>(pow(static_cast<double>(31) / 32.0, 2.2) *
                             algo_out.ltm_out.ltm_result.ltm_clipping_thd_hw /
                             static_cast<double>(1 << cv_bsh) +
                         0.5);
    meta_p1->prot.ltm_r1.LTM_CVNODE_GRP16.bits.LTM_CVNODE_32 =
        static_cast<int>(pow(static_cast<double>(32) / 32.0, 2.2) *
                             algo_out.ltm_out.ltm_result.ltm_clipping_thd_hw /
                             static_cast<double>(1 << cv_bsh) +
                         0.5);

    transformAlgo2Curve(algo_out.ltm_out.ltm_result.ltm_curve_mode,
                        algo_out.ltm_out.ltm_result.ltm_blk_x_num,
                        algo_out.ltm_out.ltm_result.ltm_blk_y_num,
                        &(algo_out.ltm_out.ltm_result.ltm_tone_curve[0]),
                        &(meta_p1->prot.ltm_r1.LTMTC_CURVE[0]),
                        &(meta_p1->prot.ltm_r1.LTMTC_CLP[0]));
  }

  // LTMS
  meta_p1->prot.ltms_r1.LTMS_MAX_DIV.bits.LTMS_CLIP_TH_ALPHA_BASE =
      algo_out.ltms_out.ltm_global_clipping_thd;
  meta_p1->prot.ltms_r1.LTMS_MAX_DIV.bits.LTMS_CLIP_TH_ALPHA_BASE_SHIFT_BIT =
      algo_out.ltms_out.shift_bit;
  meta_p1->prot.ltms_r1.LTMS_BLKHIST_LB.bits.LTMS_BLKHIST_LB =
      algo_out.ltms_out.ltms_blkhist_lb;
  meta_p1->prot.ltms_r1.LTMS_BLKHIST_MB.bits.LTMS_BLKHIST_MB =
      algo_out.ltms_out.ltms_blkhist_mb;
  meta_p1->prot.ltms_r1.LTMS_BLKHIST_UB.bits.LTMS_BLKHIST_UB =
      algo_out.ltms_out.ltms_blkhist_ub;
  meta_p1->prot.ltms_r1.LTMS_BLKHIST_INT.bits.LTMS_BLKHIST_INT1 =
      algo_out.ltms_out.ltms_blkhist_int1;
  meta_p1->prot.ltms_r1.LTMS_BLKHIST_INT.bits.LTMS_BLKHIST_INT2 =
      algo_out.ltms_out.ltms_blkhist_int2;
  meta_p1->prot.ltms_r1.LTMS_CLIP_TH_CAL.bits.LTMS_CLP_HLTHD =
      algo_out.ltms_out.ltms_clp_hlthd;
  meta_p1->prot.ltms_r1.LTMS_CLIP_TH_CAL.bits.LTMS_CLP_STARTBIN =
      algo_out.ltms_out.ltms_clp_startbin;
  meta_p1->prot.ltms_r1.LTMS_CLIP_TH_LB.bits.LTMS_CLP_LB =
      algo_out.ltms_out.ltms_clp_lb;
  meta_p1->prot.ltms_r1.LTMS_CLIP_TH_HB.bits.LTMS_CLP_HB =
      algo_out.ltms_out.ltms_clp_hb;
  meta_p1->prot.ltms_r1.LTMS_GLBHIST_INT.bits.LTMS_GLBHIST_INT =
      algo_out.ltms_out.ltms_glbhist_int;
  // meta_p1->prot.ltms_r1.LTMS_GLBHIST_WINX.bits.LTMS_GLBHIST_WIN_X_START =
  //   algo_out.ltms_out.ltms_glbhist_window.ltms_glbhist_win_x_start;
  // meta_p1->prot.ltms_r1.LTMS_GLBHIST_WINX.bits.LTMS_GLBHIST_WIN_X_END =
  //   algo_out.ltms_out.ltms_glbhist_window.ltms_glbhist_win_x_end;
  // meta_p1->prot.ltms_r1.LTMS_GLBHIST_WINY.bits.LTMS_GLBHIST_WIN_Y_START =
  //   algo_out.ltms_out.ltms_glbhist_window.ltms_glbhist_win_y_start;
  // meta_p1->prot.ltms_r1.LTMS_GLBHIST_WINY.bits.LTMS_GLBHIST_WIN_Y_END =
  //   algo_out.ltms_out.ltms_glbhist_window.ltms_glbhist_win_y_end;
  // LTM
  meta_p1->prot.ltm_r1.LTM_CTRL.bits.LTM_GAMMA_EN =
      algo_out.ltm_out.ltm_result.ltm_gamma_en;
  meta_p1->prot.ltm_r1.LTM_CTRL.bits.LTM_CURVE_CP_MODE =
      algo_out.ltm_out.ltm_result.ltm_curve_mode;
  meta_p1->prot.ltm_r1.LTM_BLK_NUM.bits.LTM_BLK_X_NUM =
      algo_out.ltm_out.ltm_result.ltm_blk_x_num;
  meta_p1->prot.ltm_r1.LTM_BLK_NUM.bits.LTM_BLK_Y_NUM =
      algo_out.ltm_out.ltm_result.ltm_blk_y_num;
  meta_p1->prot.ltm_r1.LTM_CLIP.bits.LTM_GAIN_TH =
      algo_out.ltm_out.ltm_result.ltm_gain_th;
  meta_p1->prot.ltm_r1.LTM_CFG.bits.LTM_LTM_ENGINE_EN = 1;   // SW Class 5
  meta_p1->prot.ltm_r1.LTM_CFG.bits.LTM_LTM_CG_DISABLE = 0;  // SW Class 5
  meta_p1->prot.ltm_r1.LTM_CFG.bits.LTM_CHKSUM_EN = 0;       // SW Class 5
  meta_p1->prot.ltm_r1.LTM_CFG.bits.LTM_CHKSUM_SEL = 0;      // SW Class 5
  meta_p1->prot.ltm_r1.LTM_CLIP_TH.bits.LTM_CLIP_TH =
      algo_out.ltm_out.ltm_result.ltm_clipping_thd_hw;
  meta_p1->prot.ltm_r1.LTM_GAIN_MAP.bits.LTM_MAP_LOG_EN =
      algo_out.ltm_out.ltm_result.ltm_map_log_en;
  meta_p1->prot.ltm_r1.LTM_GAIN_MAP.bits.LTM_WGT_LOG_EN =
      algo_out.ltm_out.ltm_result.ltm_wgt_log_en;
  meta_p1->prot.ltm_r1.LTM_GAIN_MAP.bits.LTM_NONTRAN_MAP_TYPE =
      algo_out.ltm_out.ltm_result.ltm_montran_map_type;
  meta_p1->prot.ltm_r1.LTM_GAIN_MAP.bits.LTM_TRAN_MAP_TYPE =
      algo_out.ltm_out.ltm_result.ltm_tran_map_type;
  meta_p1->prot.ltm_r1.LTM_GAIN_MAP.bits.LTM_TRAN_WGT_TYPE =
      algo_out.ltm_out.ltm_result.ltm_tran_wgt_type;
  meta_p1->prot.ltm_r1.LTM_GAIN_MAP.bits.LTM_TRAN_WGT =
      algo_out.ltm_out.ltm_result.ltm_tran_wgt;
  meta_p1->prot.ltm_r1.LTM_GAIN_MAP.bits.LTM_RANGE_SCL =
      algo_out.ltm_out.ltm_result.ltm_range_scl;
  meta_p1->prot.ltm_r1.LTM_OUT_STR.bits.LTM_OUT_STR = 16;  // SW Class 5
  // AE Debug Use settings from ae_info
  meta_p1->prot.ltm_r1.LTM_ACT_WIN_X.bits.LTM_ACT_WIN_X_START = 0;
  meta_p1->prot.ltm_r1.LTM_ACT_WIN_X.bits.LTM_ACT_WIN_X_END = 8191;
  meta_p1->prot.ltm_r1.LTM_ACT_WIN_Y.bits.LTM_ACT_WIN_Y_START = 0;
  meta_p1->prot.ltm_r1.LTM_ACT_WIN_Y.bits.LTM_ACT_WIN_Y_END = 8191;
  return;
}

struct temp_module_for_ut {
  uint32_t module_memner_1;
  uint32_t module_memner_2;
  uint32_t module_memner_3;
};
enum { UT_STAGE_PREPARE = 0, UT_STAGE_CHECK, UT_STAGE_NUM };

void cacheUT() {
  temp_module_for_ut temp_module[50] = {};
  auto tuning_cache_mgr = TuningCacheMgr::getInstance(0);
  ModuleInfo module_info;

  printf("[config] for cam_obc_r1 \n");
  module_info.module = kTuningCache_Module_cam_obc_r1;
  module_info.dataSize = sizeof(temp_module_for_ut);
  tuning_cache_mgr->config(module_info);

  TUNING_CACHE_SYSTEM_INFO_T system_info;
  TUNING_CACHE_OUT_T cache_info;

  TUNING_CACHE_KEY_T key;
  std::deque<TUNING_CACHE_KEY_T> cache_keys;

  key.module = module_info.module;
  key.module_enable = true;
  key.nvram_index = 0;
  cache_keys.push_back(key);

  for (auto stage = 0; stage < UT_STAGE_NUM; stage++) {
    for (auto i = 0; i < 50; i++) {
      cache_info.cache_buffer_for_read[module_info.module] = NULL;
      cache_info.cache_buffer_for_write[module_info.module] = NULL;
      cache_info.modules_for_read.reset();
      cache_info.modules_for_write.reset();

      // change iso
      system_info.iso = (i + 100) * 103 / 100;

      // change data for write
      temp_module[i].module_memner_1 = i;
      temp_module[i].module_memner_2 = i + 1;
      temp_module[i].module_memner_3 = i + 2;

      tuning_cache_mgr->searchCacheForRead(cache_keys, &(system_info),
                                           &(cache_info));

      if (stage == UT_STAGE_CHECK) {
        void* addr = cache_info.cache_buffer_for_read[module_info.module];
        bool cache_hit = cache_info.modules_for_read.test(module_info.module);

        if (cache_hit && (addr != NULL)) {
          int n = 0;
          n = memcmp(addr, &temp_module[i], module_info.dataSize);
          if (n != 0)
            printf("[searchCacheForRead] Cache hit, compare fail\n");
        } else {
          printf("[searchCacheForRead] Cache miss, fail\n");
        }
      }
    }
  }

  return;
}

void checkMetaTuning(void* golden, void* data, int rule) {
  mtk_img_uapi_meta_raw_stats_cfg* p_golden_meta =
      reinterpret_cast<mtk_img_uapi_meta_raw_stats_cfg*>(golden);
  mtk_img_uapi_meta_raw_stats_cfg* p_data_meta =
      reinterpret_cast<mtk_img_uapi_meta_raw_stats_cfg*>(data);

  static mtk_img_uapi_meta_raw_stats_cfg temp;

#ifndef TRAW_WO_RAW_MOD
  int offset_obc =
      ((__u8)offsetof(mtk_img_uapi_meta_raw_stats_cfg, prot.obc_t1));
#endif
  int offset_ee = ((__u8)offsetof(mtk_img_uapi_meta_raw_stats_cfg, prot.ee_d1));
  int offset_cnr =
      ((__u8)offsetof(mtk_img_uapi_meta_raw_stats_cfg, prot.cnr_d1));
  int offset_aks =
      ((__u8)offsetof(mtk_img_uapi_meta_raw_stats_cfg, prot.aks_d1));
  int offset_snrs =
      ((__u8)offsetof(mtk_img_uapi_meta_raw_stats_cfg, prot.snrs_d1));
  int offset_snr =
      ((__u8)offsetof(mtk_img_uapi_meta_raw_stats_cfg, prot.snr_d1));

  int result = 0;

#ifndef TRAW_WO_RAW_MOD
  if (p_data_meta->prot.obc_t1_enable) {
    void* addr_golden = p_golden_meta + offset_obc;
    void* addr_data = p_golden_meta + offset_obc;
    result =
        memcmp(addr_golden, addr_data, sizeof(mtk_img_uapi_regmap_raw_obc));
    if (result != 0)
      printf("checkMetaTuning fail obc\n");
  }
#endif
  if (p_data_meta->prot.snr_d1_enable) {
    void* addr_golden = p_golden_meta + offset_snr;
    void* addr_data = p_golden_meta + offset_snr;
    result =
        memcmp(addr_golden, addr_data, sizeof(mtk_img_uapi_snr_param_prot));
    if (result != 0)
      printf("checkMetaTuning fail snr\n");
  }

  if (p_data_meta->prot.snrs_d1_enable) {
    void* addr_golden = p_golden_meta + offset_snrs;
    void* addr_data = p_golden_meta + offset_snrs;
    result =
        memcmp(addr_golden, addr_data, sizeof(mtk_img_uapi_regmap_raw_snrs));
    if (result != 0)
      printf("checkMetaTuning fail snrs\n");
  }

  if (p_data_meta->prot.aks_d1_enable) {
    void* addr_golden = p_golden_meta + offset_aks;
    void* addr_data = p_golden_meta + offset_aks;
    result =
        memcmp(addr_golden, addr_data, sizeof(mtk_img_uapi_regmap_raw_aks));
    if (result != 0)
      printf("checkMetaTuning fail snr\n");
  }

  if (p_data_meta->prot.cnr_d1_enable) {
    void* addr_golden = p_golden_meta + offset_cnr;
    void* addr_data = p_golden_meta + offset_cnr;
    result =
        memcmp(addr_golden, addr_data, sizeof(mtk_img_uapi_regmap_raw_cnr));
    if (result != 0)
      printf("checkMetaTuning fail obc\n");
  }

  if (p_data_meta->prot.ee_d1_enable) {
    void* addr_golden = p_golden_meta + offset_ee;
    void* addr_data = p_golden_meta + offset_ee;
    result = memcmp(addr_golden, addr_data, sizeof(mtk_img_uapi_regmap_raw_ee));
    if (result != 0)
      printf("checkMetaTuning fail obc\n");
  }

  return;
}

intptr_t read_tuning_statistics(const int64_t feature,
      const int64_t stage, const uint64_t size,
      mtk::isphal::IspTuningStatisticsP2& tuning_statistics) {
  intptr_t ptr;
  return ptr;
}

#define LPNR_FEATURE EFeature_Capture_lpnr

int64_t LPNR_IMGSYS_STAGE[6] = {
  EStage_TR_R2Y,        // TRAW
  EStage_P2_MS_F3,      // DIP
  EStage_P2_MS_F2,      // DIP
  EStage_P2_MS_F1,      // DIP
  EStage_P2_MS_F0_H,    // DIP
  EStage_P2_Y2Y_PQ_DIP  // DIP+PQ (DL)
};

#define MCNR_FEATURE EFeature_Preview

int64_t MCNR_IMGSYS_STAGE[16] = {
  EStage_TR_Y2Y_F1,          // TRAW
  EStage_TR_Y2Y_F4,          // TRAW
  //
  EStage_LTR_ME_L1,          // TRAW+ME (DL)
  EStage_ME_3PASS_MODE0,     // ME
  EStage_ME_3PASS_MM,        // ME
  EStage_ME_3PASS_MODE1,     // ME
  //
  EStage_WPE_LTR_Y2Y_F1,     // WPE+TRAW (DL)
  EStage_LTR_Y2Y_F4,         // TRAW
  EStage_LTR_VBI,            // TRAW
  EStage_P2_IDI,             // DIP
  EStage_P2_MS_F_SMALL,      // DIP
  EStage_P2_MS_F4,           // DIP
  EStage_P2_MS_F3,           // DIP
  EStage_P2_MS_F2,           // DIP
  EStage_P2_MS_F1,           // DIP
  EStage_WPE_P2_PQDIP_MS_F0  // WPE+DIP+PQ (DL)
};


static void show_usage(std::string name) {
    std::cerr << "Usage: " << name << " <option(s)> SOURCES\n"
              << "Options:\n"
              << "\t-h,--help\t\tShow this help message\n"
              << "\t-s,--scenario SCENARIO\t"
              << "Specify the target scenario "
              << "(MCNR or LPNR) to generate metabuf"
              << std::endl;
}

/*******************************************************************************
 *  Main Function
 *  adb cmd:
 *    adb root
 *    adb shell vendor/bin/HalISP_V4L2
 ********************************************************************************/
int main(int argc, char** argv) {
  // arg handling
  if (argc < 3) {
    show_usage(argv[0]);
    return 1;
  }
  std::string scenario;
  for (int i = 1; i < argc; ++i) {
    std::string arg = argv[i];
    if ((arg == "-h") || (arg == "--help")) {
      show_usage(argv[0]);
      return 0;
    } else if ((arg == "-s") || (arg == "--scenario")) {
      if (i + 1 < argc) {
        scenario = argv[++i];
      } else {
        std::cerr << "--scenario option requires one argument." << std::endl;
        return 1;
      }
    }
  }

  if ((scenario != "LPNR") && (scenario != "MCNR")) {
    std::cerr << "scenario only support MCNR or LPNR" << std::endl;
    return 1;
  }

  std::cout << "Let the hunt begin! Scenario: " << scenario << std::endl;
  auto ret = 0;

  struct mtk_cam_uapi_meta_raw_stats_cfg meta_p1;

  getFake3AMeta(&meta_p1);

  printf("size of cam meta is %d\n", sizeof(mtk_cam_uapi_meta_raw_stats_cfg));


  // sensor index and dev
  uint32_t sensorIdx = 0;
  uint32_t sensorDev = 1;
  int64_t  userID = 0;

  uint32_t i4TgWidth = 4000, i4TgHeight = 3000;
  uint32_t i4ISPRawWidth = 4000, i4ISPRawHeight = 3000;
  //--------- use fake tg size ------------
  printf("[%s] TG size(%d,%d)\n", __FUNCTION__, i4TgWidth, i4TgHeight);
  // Get Bin info
  printf("[%s] BIN size(%d,%d)\n", __FUNCTION__, i4ISPRawWidth, i4ISPRawHeight);

  // instance dev=1, idx=0
  auto halisp =
      mtk::ispcf::IHalISPAdapter::createInstance(sensorIdx, userID);

  if (halisp) {
    uint32_t magicNum = 0;
    // meta buffer for preview
    int64_t feature_id = 0;
    int64_t stage_id = 0;

    int ret = 0;

    // getSlkDefaultSetting(i4TgWidth, i4TgHeight, &meta_p1);

    // getLtmDefaultSetting(&meta_p1);

    // set feature & stage for camsys
    feature_id = (scenario == "LPNR") ? LPNR_FEATURE : MCNR_FEATURE;
    stage_id = EStage_Camsys_normal;
    std::string camsys_feature_str(strEFeature[feature_id]);
    std::string camsys_stage_str(strEStage[stage_id]);
    printf("Camsys: feature %s, stage: %s\n",
            camsys_feature_str.c_str(), camsys_stage_str.c_str());

    // set sensor mode preview
    halisp->setSensorMode(0);

    // set config info for isp
    mtk_isp_config configInfo;
    configInfo.tg_width = i4TgWidth;
    configInfo.tg_height = i4TgHeight;
    configInfo.sub_sample_count = 1;
    ret = halisp->config4Camsys(configInfo);

    // set mock mode
    ret = halisp->init4CamSys("ISP_GTEST_UT", true);

    // allocate p1 reg buffer
    void* pCamsysMeta = &meta_p1;
    uint32_t tuningSizeP1 = sizeof(struct mtk_cam_uapi_meta_raw_stats_cfg);

    // setup p1 tuning buffer
    mtk::isphal::IspTuningBufferP1 tuningbufP1;
    mtk::isphal::Buffer regBuf1((intptr_t)pCamsysMeta, 0, 0, tuningSizeP1);
    tuningbufP1.p1_meta_buffer = regBuf1;

    printf("[%s] register buffer address %lld, %p\n", __FUNCTION__,
           (int64_t)(intptr_t)pCamsysMeta, pCamsysMeta);

    // set metadata tag
    std::vector<mtk_hal3a_metaset*> requestQ;
    mtk_hal3a_metaset myReq;
    mtk::hal3a::UPDATE_ENTRY_SINGLE<MINT32>(&myReq.halMeta,
                                   MTK_P1NODE_PROCESSOR_MAGICNUM, magicNum);
    mtk::hal3a::UPDATE_ENTRY_SINGLE<MINT64>(&myReq.halMeta,
                                   MTK_TUNING_FEATURE_STREAMING_HINT,
                                   feature_id);
    mtk::hal3a::UPDATE_ENTRY_SINGLE<MINT64>(&myReq.halMeta,
                                   MTK_TUNING_FEATURE_CAPTURE_HINT,
                                   feature_id);
    requestQ.push_back(&myReq);

    // get tuning buffer for one frame
    ret = halisp->getCamSysMetaTuning(magicNum, magicNum, requestQ,
                                      tuningbufP1, 0);
    printf("[%s] ret of getCamSysMetaTuning %d\n", __FUNCTION__, ret);

    meta_p1.dgn_param.gain = 1024;
    meta_p1.wb_param.gain_r = 1026;
    meta_p1.wb_param.gain_g = 511;
    meta_p1.wb_param.gain_b = 1027;

    // dump meta for camsys
    FILE* pFileCamsys;
    char filePath[512] = {'\0'};
    char fileName[256] = {'\0'};
    // // char* fileName = DUMP_FOLDER + "tuning_P1.meta";
    if (snprintf(fileName, sizeof(fileName), "%s_%s_P1.meta",
                 camsys_feature_str.c_str(), camsys_stage_str.c_str()) < 0) {
      printf("[ERROR] camsys meta snprintf fail.\n");
    }
    snprintf(filePath, sizeof(filePath), "%s%s", DUMP_FOLDER, fileName);
    pFileCamsys = fopen(filePath, "wb");
    if (pFileCamsys != NULL) {
      if (fwrite(pCamsysMeta, sizeof(struct mtk_cam_uapi_meta_raw_stats_cfg),
                 1, pFileCamsys) != 1) {
        printf("[ERROR] fwrite for camsys meta fail. (addr:%p, size:%d)\n",
               pCamsysMeta, sizeof(struct mtk_cam_uapi_meta_raw_stats_cfg));
      }

      fclose(pFileCamsys);
    } else {
      printf("can not fopen for camsys meta\n");
    }

    mtk_hal3a_metaset result3A;
    mtk_hal3a_metaset result3A_imgsys;
    mtk_frame_info frame_info = {};

    // get the result meta for this magnum =1
    ret = halisp->getResultByFrameID(magicNum, frame_info, &result3A);
    printf("[%s] ret of get %d\n", __FUNCTION__, ret);

    int dgnEn = meta_p1.dgn_enable;
    int dgnGain = meta_p1.dgn_param.gain;

    int wbEn = meta_p1.wb_enable;
    int wbGain = meta_p1.wb_param.gain_g;

    int obc_r1_en = meta_p1.prot.obc_r1_enable;
    int obcOffset = meta_p1.prot.obc_r1.OBC_OFFSET_GB.val;

    printf("UT: DGN en %d, gain %d\n", dgnEn, dgnGain);
    printf("UT: WB  en %d, gain %d\n", wbEn, wbGain);
    printf("UT: OBC en %d, OBC offset %d\n", obc_r1_en, obcOffset);

    printf("DM status: %d, DM_INTP_CRS        (0x%08x)\n",
           meta_p1.prot.dm_tuning_enable, meta_p1.prot.dm_r1.DM_INTP_CRS.val);

    printf("GGM status: %d, GGM_LUT           (0x%08x)\n",
           meta_p1.prot.ggm_r1_tuning_enable, meta_p1.prot.ggm_r1.GGM_LUT[0]);

    printf("G2C status: %d, G2C_CONV_0A       (0x%08x)\n",
           meta_p1.prot.g2c_r1_enable, meta_p1.prot.g2c_r1.G2C_CONV_0A.val);

    // setup metadata for TNR input
    NSCam::IMetadata::IEntry entryTNR1(MTK_ISP_TNR_FRAME_INDEX);
    entryTNR1.push_back(0, NSCam::Type2Type<MINT32>());
    result3A_imgsys.halMeta.update(MTK_ISP_TNR_FRAME_INDEX, entryTNR1);

    NSCam::IMetadata::IEntry entryTNR2(MTK_ISP_TNR_SCALE_INDEX);
    entryTNR2.push_back(1, NSCam::Type2Type<MINT32>());
    result3A_imgsys.halMeta.update(MTK_ISP_TNR_SCALE_INDEX, entryTNR2);

    NSCam::IMetadata::IEntry entryTNR3(MTK_ISP_TNR_TOTAL_SCALE);
    entryTNR3.push_back(2, NSCam::Type2Type<MINT32>());
    result3A_imgsys.halMeta.update(MTK_ISP_TNR_TOTAL_SCALE, entryTNR3);

    // end of setup TNR metadata input

    // setup metadata for p2 input
    // EFeature_LPNR_Mode_0 = 40
    // EFeature_Simple_Capture = 44
    NSCam::IMetadata::IEntry entry0(MTK_TUNING_FEATURE_CAPTURE_HINT);
    entry0.push_back(44, NSCam::Type2Type<MINT64>());  // CAP feature
    result3A_imgsys.halMeta.update(MTK_TUNING_FEATURE_CAPTURE_HINT, entry0);

    // setup feature metadata for p2 input
    // (P2 get feature by tag MTK_TUNING_FEATURE_STREAMING_HINT now)
    NSCam::IMetadata::IEntry entry16(MTK_TUNING_FEATURE_STREAMING_HINT);
    entry16.push_back(44, NSCam::Type2Type<MINT64>());  // CAP feature
    result3A.halMeta.update(MTK_TUNING_FEATURE_STREAMING_HINT, entry16);

    // setup metadata for p2 input
    NSCam::IMetadata::IEntry entry1(MTK_ISPHAL_IMGO);
    entry1.push_back(1, NSCam::Type2Type<MUINT8>());  // RPG enable
    result3A_imgsys.halMeta.update(MTK_ISPHAL_IMGO, entry1);

    // setup metadata for p2 input
    NSCam::IMetadata::IEntry entry12(MTK_ISPHAL_IMGO_TYPE);
    entry12.push_back(1, NSCam::Type2Type<MINT32>());  // RAW TYPE
    result3A.halMeta.update(MTK_ISPHAL_IMGO_TYPE, entry12);

    // setup metadata for p2 input
    NSCam::IMetadata::IEntry entry13(MTK_ISP_P2_TUNING_UPDATE_MODE);
    entry13.push_back(
        0, NSCam::Type2Type<MUINT8>());  // MTK_ISP_P2_TUNING_UPDATE_MODE
    result3A_imgsys.halMeta.update(MTK_ISP_P2_TUNING_UPDATE_MODE, entry13);

    // setup metadata for p2 input
    NSCam::IMetadata::IEntry entry14(MTK_ISP_P2_PROCESSED_RAW);
    entry14.push_back(0, NSCam::Type2Type<MINT32>());  // RAW TYPE
    result3A_imgsys.halMeta.update(MTK_ISP_P2_PROCESSED_RAW, entry14);

    // setup metadata for p2 input
    NSCam::IMetadata::IEntry entry15(MTK_ISP_P2_IN_IMG_FMT);
    entry15.push_back(
        0, NSCam::Type2Type<MUINT8>());  // MTK_ISP_P2_TUNING_UPDATE_MODE
    result3A_imgsys.halMeta.update(MTK_ISP_P2_IN_IMG_FMT, entry15);

    NSCam::IMetadata::IEntry entry2(MTK_CONTROL_CAPTURE_INTENT);
    entry2.push_back(
      static_cast<MINT32>(MTK_CONTROL_CAPTURE_INTENT_PREVIEW),
                     NSCam::Type2Type<MINT32>());
    result3A.appMeta.update(MTK_CONTROL_CAPTURE_INTENT, entry2);

    NSCam::IMetadata::IEntry entry21(MTK_TONEMAP_MODE);
    entry21.push_back(static_cast<MUINT8>(MTK_TONEMAP_MODE_FAST),
                      NSCam::Type2Type<MUINT8>());
    result3A.appMeta.update(MTK_TONEMAP_MODE, entry21);

    NSCam::IMetadata::IEntry entry3(MTK_P1NODE_BIN_SIZE);
    NSCam::MSize rpRzInSize;
    rpRzInSize.w = i4ISPRawWidth;
    rpRzInSize.h = i4ISPRawHeight;
    entry3.push_back(rpRzInSize, NSCam::Type2Type<NSCam::MSize>());
    result3A.halMeta.update(MTK_P1NODE_BIN_SIZE, entry3);

    NSCam::IMetadata::IEntry entry4(MTK_P1NODE_BIN_CROP_REGION);
    NSCam::MRect rpP1Crop;
    rpP1Crop.p.x = 0;
    rpP1Crop.p.y = 0;
    rpP1Crop.s.w = i4ISPRawWidth;
    rpP1Crop.s.h = i4ISPRawHeight;
    entry4.push_back(rpP1Crop, NSCam::Type2Type<NSCam::MRect>());
    result3A.halMeta.update(MTK_P1NODE_BIN_CROP_REGION, entry4);

    // setup metadata for me fwmm input
    NSCam::IMetadata::IEntry entry_me(MTK_ME_L0_SIZE);
    NSCam::MSize me_l0_size;
    me_l0_size.w = 576;
    me_l0_size.h = 432;
    entry_me.push_back(me_l0_size, NSCam::Type2Type<NSCam::MSize>());
    result3A_imgsys.halMeta.update(MTK_ME_L0_SIZE, entry_me);

// disable p2 temporally
#if 1
    mtk_img_uapi_meta_raw_stats_cfg temp_meta_tuning_p2[50];
    memset(&temp_meta_tuning_p2, 0,
           sizeof(mtk_img_uapi_meta_raw_stats_cfg) * 50);

    // matadata
    mtk_halisp_metaset meta_from_camsys;
    meta_from_camsys.appMeta = &result3A.appMeta;
    meta_from_camsys.halMeta = &result3A.halMeta;
    mtk_halisp_metaset imgsys_meta;
    NSCam::IMetadata local_hal_meta_imgsys = {};
    NSCam::IMetadata local_app_meta_imgsys = {};
    imgsys_meta.appMeta = &local_hal_meta_imgsys;
    imgsys_meta.halMeta = &local_app_meta_imgsys;

    printf("size of dip meta is %d\n", sizeof(mtk_img_uapi_meta_raw_stats_cfg));

    // allocate p2 meta buffer
    mtk_img_uapi_meta_raw_stats_cfg meta_tuning_p2;
    void* pTuningP2 = &meta_tuning_p2;
    uint32_t tuningSizeP2 = sizeof(mtk_img_uapi_meta_raw_stats_cfg);

    // setup tuningControl
    mtk::isphal::IspTuningControl tuningCtrl;
    tuningCtrl.update_mode = mtk::isphal::kIspUpdateModeAuto;
    tuningCtrl.mock = true;

// example size for each buffer
#define P1_STA_DATA_SIZE (300)
#define P2_STA_DATA_SIZE (500)
#define AINR_CCM_DATA_SIZE (100)
#define AINR_LTM_DATA_SIZE (100)
#define DUAL_SYN_DATA_SIZE (200)

    // statistics from p1, p2, and reserved buffer
    std::vector<uint8_t> statP1, statP2, rsv1, rsv2, rsv3;

    statP1.resize(P1_STA_DATA_SIZE);
    statP2.resize(P2_STA_DATA_SIZE);
    rsv1.resize(AINR_CCM_DATA_SIZE);
    rsv2.resize(AINR_LTM_DATA_SIZE);
    rsv3.resize(DUAL_SYN_DATA_SIZE);

    /************************************/
    /***** Setup p2 output buffer *******/
    /************************************/
    mtk::isphal::IspTuningBufferP2 tuningbufP2;

    mtk::isphal::PQInfo info;
    info.CropSize.width = 1000;
    info.CropSize.height = 800;
    info.OutSize.width = 1200;
    info.OutSize.height = 960;
    info.serial_id = 0;
    info.ctrl = mtk::isphal::kIspPQControlModeAuto;
    tuningbufP2.pq_info.push_back(info);

    mtk::isphal::WPEInfo wpe_info_m, wpe_info_t;

    wpe_info_m.buf_id = mtk::isphal::kWPE_EIS;
    wpe_info_m.is_motion = true;
    tuningbufP2.wpe_info.push_back(wpe_info_m);

    wpe_info_t.buf_id = mtk::isphal::kWPE_TNR;
    wpe_info_t.is_motion = false;
    tuningbufP2.wpe_info.push_back(wpe_info_t);

    /********************************************/
    /***** Setup ME output buffer (mode0) *******/
    /********************************************/
    mtk_isp_buf_info bufferInfo;
    ret = halisp->queryISPBufferInfo(&bufferInfo);
    std::vector<uint8_t> camsys_stat, imgsys_stat, imgsys_hist,
                         IN_HWME_STAT_0, IN_HWME_STAT_1,
                         IN_HWME_MODE_0_TUN_BUF,
                         IN_FWME_FST, IN_FWMM_MMG_FBFST,
                         IN_FWMM_MMG_RST, IN_GYRO_MV,
                         OUT_FWME_FST, OUT_FWMM_MMG_FBFST,
                         OUT_FWMM_MMG_RST, OUT_FWMM_MIL;

    /************************************/
    /***** Setup p2 input buffer  *******/
    /************************************/
    mtk::isphal::IspTuningStatisticsP2 tuningStat;

    // camsys_statistics
    camsys_stat.resize(bufferInfo.camsys_stat_size);
    mtk::isphal::Buffer camsys_stat_buf((intptr_t)camsys_stat.data(),
        0, 0, bufferInfo.camsys_stat_size);
    tuningStat.camsys_statistics = camsys_stat_buf;
    // imgsys_statistics
    imgsys_stat.resize(738624);
    mtk::isphal::Buffer imgsys_stat_buf((intptr_t)imgsys_stat.data(),
        0, 0, 738624);
    tuningStat.imgsys_statistics = imgsys_stat_buf;
    // imgsys_hist_buffer
    imgsys_hist.resize(bufferInfo.imgsys_hist_buf_size);
    mtk::isphal::Buffer imgsys_hist_buf((intptr_t)imgsys_hist.data(),
        0, 0, bufferInfo.imgsys_hist_buf_size);
    tuningStat.imgsys_hist_buffer = imgsys_hist_buf;
    // kISPExtBif_IN_HWME_STAT_0
    IN_HWME_STAT_0.resize(738624);
    mtk::isphal::Buffer IN_HWME_STAT_0_buf((intptr_t)IN_HWME_STAT_0.data(),
        0, 0, 738624);
    tuningStat.reserved[mtk::isphal::kISPExtBif_IN_HWME_STAT_0] =
        IN_HWME_STAT_0_buf;
    // kISPExtBif_IN_HWME_STAT_1
    IN_HWME_STAT_1.resize(738624);
    mtk::isphal::Buffer IN_HWME_STAT_1_buf((intptr_t)IN_HWME_STAT_1.data(),
        0, 0, 738624);
    tuningStat.reserved[mtk::isphal::kISPExtBif_IN_HWME_STAT_1] =
        IN_HWME_STAT_1_buf;
    // kISPExtBif_IN_HWME_MODE_0_TUN_BUF
    IN_HWME_MODE_0_TUN_BUF.resize(222168);
    mtk::isphal::Buffer IN_HWME_MODE_0_TUN_BUF_buf(
        (intptr_t)IN_HWME_MODE_0_TUN_BUF.data(), 0, 0, 222168);
    tuningStat.reserved[mtk::isphal::kISPExtBif_IN_HWME_MODE_0_TUN_BUF] =
        IN_HWME_MODE_0_TUN_BUF_buf;
    // kISPExtBif_IN_FWME_FST
    IN_FWME_FST.resize(bufferInfo.fwme_fst_meta_size);
    mtk::isphal::Buffer IN_FWME_FST_buf((intptr_t)IN_FWME_FST.data(),
        0, 0, bufferInfo.fwme_fst_meta_size);
    tuningStat.reserved[mtk::isphal::kISPExtBif_IN_FWME_FST] = IN_FWME_FST_buf;
    // kISPExtBif_IN_FWMM_MMG_FBFST
    IN_FWMM_MMG_FBFST.resize(bufferInfo.fwmm_mmg_fbfst_meta_size);
    mtk::isphal::Buffer IN_FWMM_MMG_FBFST_buf(
        (intptr_t)IN_FWMM_MMG_FBFST.data(), 0, 0,
        bufferInfo.fwmm_mmg_fbfst_meta_size);
    tuningStat.reserved[mtk::isphal::kISPExtBif_IN_FWMM_MMG_FBFST] =
        IN_FWMM_MMG_FBFST_buf;
    // kISPExtBif_IN_FWMM_MMG_RST
    IN_FWMM_MMG_RST.resize(bufferInfo.fwmm_mmg_rst_meta_size);
    mtk::isphal::Buffer IN_FWMM_MMG_RST_buf((intptr_t)IN_FWMM_MMG_RST.data(),
        0, 0, bufferInfo.fwmm_mmg_rst_meta_size);
    tuningStat.reserved[mtk::isphal::kISPExtBif_IN_FWMM_MMG_RST] =
        IN_FWMM_MMG_RST_buf;
    // kISPExtBif_IN_GYRO_MV
    IN_GYRO_MV.resize(3072);
    mtk::isphal::Buffer IN_GYRO_MV_buf((intptr_t)IN_GYRO_MV.data(),
        0, 0, 3072);
    tuningStat.reserved[mtk::isphal::kISPExtBif_IN_GYRO_MV] = IN_GYRO_MV_buf;
    // kISPExtBif_OUT_FWME_FST
    OUT_FWME_FST.resize(bufferInfo.fwme_fst_meta_size);
    mtk::isphal::Buffer OUT_FWME_FST_buf((intptr_t)OUT_FWME_FST.data(),
        0, 0, bufferInfo.fwme_fst_meta_size);
    tuningStat.reserved[mtk::isphal::kISPExtBif_OUT_FWME_FST] =
        OUT_FWME_FST_buf;
    // kISPExtBif_OUT_FWMM_MMG_FBFST
    OUT_FWMM_MMG_FBFST.resize(bufferInfo.fwmm_mmg_fbfst_meta_size);
    mtk::isphal::Buffer OUT_FWMM_MMG_FBFST_buf(
        (intptr_t)OUT_FWMM_MMG_FBFST.data(), 0, 0,
        bufferInfo.fwmm_mmg_fbfst_meta_size);
    tuningStat.reserved[mtk::isphal::kISPExtBif_OUT_FWMM_MMG_FBFST] =
        OUT_FWMM_MMG_FBFST_buf;
    // kISPExtBif_IN_FWMM_MMG_RST
    OUT_FWMM_MMG_RST.resize(bufferInfo.fwmm_mmg_rst_meta_size);
    mtk::isphal::Buffer OUT_FWMM_MMG_RST_buf((intptr_t)OUT_FWMM_MMG_RST.data(),
        0, 0, bufferInfo.fwmm_mmg_rst_meta_size);
    tuningStat.reserved[mtk::isphal::kISPExtBif_OUT_FWMM_MMG_RST] =
        OUT_FWMM_MMG_RST_buf;
    // kISPExtBif_OUT_FWMM_MIL
    OUT_FWMM_MIL.resize(15552);
    mtk::isphal::Buffer OUT_FWMM_MIL_buf((intptr_t)OUT_FWMM_MIL.data(),
         0, 0, 15552);
    tuningStat.reserved[mtk::isphal::kISPExtBif_OUT_FWMM_MIL] =
        OUT_FWMM_MIL_buf;

    // should use binary file in codebase - start
    uint8_t fake_lsc_data[32820] = {0};
    {
      FILE* pFile1;
      char* outName = "/data/vendor/camera_dump/fake_lsc_data.bin";
      size_t dump_size = 0;
      pFile1 = fopen(outName, "rb");
      if (pFile1 != NULL) {
        if (fread(&fake_lsc_data, sizeof(fake_lsc_data), 1, pFile1) != 1) {
          printf("[ERROR] fread for fake_lsc_data fail. (addr:%p, size:%lu)",
                          &fake_lsc_data, sizeof(fake_lsc_data));
        }

        fclose(pFile1);
      } else {
        printf("can not fopen for data_2a");
      }
    }
    // should use binary file in codebase - end
    // fake lsc_t1 data
    IMetadata::Memory r_lsc_data;
    r_lsc_data.resize(sizeof(fake_lsc_data));
    ::memcpy(static_cast<MVOID*>(r_lsc_data.editArray()),
             fake_lsc_data, sizeof(fake_lsc_data));
    mtk::hal3a::UPDATE_ENTRY_SINGLE(meta_from_camsys.halMeta,
                                   MTK_LSC_TBL_DATA,
                                   r_lsc_data);

    // Update metadata_tag
    mtk::hal3a::UPDATE_ENTRY_SINGLE(meta_from_camsys.halMeta,
                                   MTK_HAL_REQUEST_REQUIRE_EXIF, 0);
    mtk::hal3a::UPDATE_ENTRY_SINGLE<MINT64>(meta_from_camsys.halMeta,
                                   MTK_TUNING_FEATURE_STREAMING_HINT,
                                   feature_id);
    mtk::hal3a::UPDATE_ENTRY_SINGLE<MINT64>(meta_from_camsys.halMeta,
                                   MTK_TUNING_FEATURE_CAPTURE_HINT,
                                   feature_id);

    mtk::isphal::Buffer regBuf2((intptr_t)pTuningP2, 0, 0, tuningSizeP2);
    tuningbufP2.p2_meta_buffer = regBuf2;

    tuningCtrl.action = (feature_id == LPNR_FEATURE) ? EAction_Capture :
                                                       EAction_Preview;
    int64_t* imgsys_stage = (feature_id == LPNR_FEATURE) ? LPNR_IMGSYS_STAGE :
                                                           MCNR_IMGSYS_STAGE;
    int64_t imgsys_stage_num = (feature_id == LPNR_FEATURE) ?
                                  (sizeof(LPNR_IMGSYS_STAGE)/sizeof(int64_t)) :
                                  (sizeof(MCNR_IMGSYS_STAGE)/sizeof(int64_t));
    for (int stage_idx = 0; stage_idx < imgsys_stage_num; stage_idx++) {
      memset(&meta_tuning_p2, 0, sizeof(mtk_img_uapi_meta_raw_stats_cfg));
      getCropDefaultSetting(i4TgWidth, i4TgHeight, meta_tuning_p2);
      // set stage for imgsys
      tuningCtrl.stage = imgsys_stage[stage_idx];
      stage_id = imgsys_stage[stage_idx];
      std::string imgsys_feature_str(strEFeature[feature_id]);
      std::string imgsys_stage_str(strEStage[stage_id]);
      printf("Imgsys[%d of %d]: feature %s, stage: %s\n",
             stage_idx, imgsys_stage_num-1,
             imgsys_feature_str.c_str(), imgsys_stage_str.c_str());

      // set tuning statistics p2
      // if ((feature_id == LPNR_FEATURE) &&
      //     (stage_id == Comm_EStage_P2_Y2Y_PQ_DIP)) {
      //   printf("bufferInfo.imgsys_stat_size:%d\n",
      //           bufferInfo.imgsys_stat_size);
      //   intptr_t buff_ptr = read_tuning_statistics(feature_id, stage_id,
      //                           bufferInfo.imgsys_stat_size, tuningStat);
      //   mtk::isphal::Buffer img_stat_buf(buff_ptr, 0, 0,
      //                                    bufferInfo.imgsys_stat_size);
      //   tuningStat.imgsys_statistics = img_stat_buf;
      // }

      ret = halisp->getImgSysMetaTuning(
          meta_from_camsys, imgsys_meta, tuningCtrl, tuningStat, tuningbufP2,
          NULL);  // note: dont care result, so output NULL.
      printf("[%s] ret of getImgSysMetaTuning %d\n", __FUNCTION__, ret);

      // dump meta for camsys
      FILE* pFileImgsys;
      filePath[512] = {'\0'};
      fileName[256] = {'\0'};
      if (snprintf(fileName, sizeof(fileName), "%s_%s_P2.meta",
          imgsys_feature_str.c_str(), imgsys_stage_str.c_str()) < 0) {
        printf("[ERROR] imgsys meta snprintf fail.\n");
      }
      snprintf(filePath, sizeof(filePath), "%s%s", DUMP_FOLDER, fileName);
      pFileImgsys = fopen(filePath, "wb");
      if (pFileImgsys != NULL) {
        if (fwrite(pTuningP2, sizeof(struct mtk_img_uapi_meta_raw_stats_cfg),
            1, pFileImgsys) != 1) {
          printf("[ERROR] fwrite for imgsys meta fail. (addr:%p, size:%d)\n",
                 pTuningP2, sizeof(struct mtk_img_uapi_meta_raw_stats_cfg));
        }

        fclose(pFileImgsys);
      } else {
        printf("can not fopen for imgsys meta\n");
      }
    }
#endif
  }
  printf("destroy instance !!\n");

  printf("GOOOOOOOOOOOOOOOOOOOOOOOOOD JOB !!\n");
  return 0;
}
