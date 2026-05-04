/* Copyright Statement:
 *
 * This software/firmware and related documentation ("MediaTek Software") are
 * protected under relevant copyright laws. The information contained herein is
 * confidential and proprietary to MediaTek Inc. and/or its licensors. Without
 * the prior written permission of MediaTek inc. and/or its licensors, any
 * reproduction, modification, use or disclosure of MediaTek Software, and
 * information contained herein, in whole or in part, shall be strictly
 * prohibited.
 *
 * MediaTek Inc. (C) 2020. All rights reserved.
 *
 * BY OPENING THIS FILE, RECEIVER HEREBY UNEQUIVOCALLY ACKNOWLEDGES AND AGREES
 * THAT THE SOFTWARE/FIRMWARE AND ITS DOCUMENTATIONS ("MEDIATEK SOFTWARE")
 * RECEIVED FROM MEDIATEK AND/OR ITS REPRESENTATIVES ARE PROVIDED TO RECEIVER
 * ON AN "AS-IS" BASIS ONLY. MEDIATEK EXPRESSLY DISCLAIMS ANY AND ALL
 * WARRANTIES, EXPRESS OR IMPLIED, INCLUDING BUT NOT LIMITED TO THE IMPLIED
 * WARRANTIES OF MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE OR
 * NONINFRINGEMENT. NEITHER DOES MEDIATEK PROVIDE ANY WARRANTY WHATSOEVER WITH
 * RESPECT TO THE SOFTWARE OF ANY THIRD PARTY WHICH MAY BE USED BY,
 * INCORPORATED IN, OR SUPPLIED WITH THE MEDIATEK SOFTWARE, AND RECEIVER AGREES
 * TO LOOK ONLY TO SUCH THIRD PARTY FOR ANY WARRANTY CLAIM RELATING THERETO.
 * RECEIVER EXPRESSLY ACKNOWLEDGES THAT IT IS RECEIVER'S SOLE RESPONSIBILITY TO
 * OBTAIN FROM ANY THIRD PARTY ALL PROPER LICENSES CONTAINED IN MEDIATEK
 * SOFTWARE. MEDIATEK SHALL ALSO NOT BE RESPONSIBLE FOR ANY MEDIATEK SOFTWARE
 * RELEASES MADE TO RECEIVER'S SPECIFICATION OR TO CONFORM TO A PARTICULAR
 * STANDARD OR OPEN FORUM. RECEIVER'S SOLE AND EXCLUSIVE REMEDY AND MEDIATEK'S
 * ENTIRE AND CUMULATIVE LIABILITY WITH RESPECT TO THE MEDIATEK SOFTWARE
 * RELEASED HEREUNDER WILL BE, AT MEDIATEK'S OPTION, TO REVISE OR REPLACE THE
 * MEDIATEK SOFTWARE AT ISSUE, OR REFUND ANY SOFTWARE LICENSE FEES OR SERVICE
 * CHARGE PAID BY RECEIVER TO MEDIATEK FOR SUCH MEDIATEK SOFTWARE AT ISSUE.
 *
 * The following software/firmware and/or related documentation ("MediaTek
 * Software") have been modified by MediaTek Inc. All revisions are subject to
 * any receiver's applicable license agreements with MediaTek Inc.
 */

#define LOG_TAG "ltm_interpreter"

#include <ltm_interpreter.h>
#include <isp_fw_interpreter/common/log_util.h>
#include <mtkcam-interfaces/utils/debug/Properties.h>
#include <mtkcam-interfaces/utils/cat/CamAutoTestLogger.h>
#include <isphalimp/utils/Properties.h>     // mtk::isphal::GET_PROP
#include <math.h>

#define ARRAYSIZE(array) (sizeof(array) / sizeof(array[0]))

namespace mtk {
namespace isphal {
namespace v1_0 {

/**
 * This function should be the same as in camsys driver.
 */
uint32_t _ltms_blk_num_tbl_select(uint32_t out_hsize,
                                  uint32_t* blk_num_x,
                                  uint32_t* blk_num_y) {
  /* default use reduced block number table */
  static const unsigned int ltm_blk_width_range[] = {
    0xffff, 392, 392, 254, 254, 134, 134, 64,
  };
  static const unsigned int ltm_blk_num_set[] = {
    10, 8, 7, 5, 4, 3, 2, 2,
  };
  uint32_t i;

  for (i = 0; i < ARRAYSIZE(ltm_blk_width_range); i += 2)
    if (out_hsize < ltm_blk_width_range[i] &&
      out_hsize >= ltm_blk_width_range[i + 1]) {
      *blk_num_x = ltm_blk_num_set[i];
      *blk_num_y = ltm_blk_num_set[i + 1];
      break;
    }

  return i < ARRAYSIZE(ltm_blk_width_range);
}

/**
 * This function should be the same as in camsys driver.
 */
uint32_t getBLK_NUM(const uint32_t width,
                    const uint32_t height,
                    uint32_t* blk_num_x,
                    uint32_t* blk_num_y) {
  uint32_t out_hsize = (width >> 1);

  if (!_ltms_blk_num_tbl_select(out_hsize, blk_num_x, blk_num_y))
    return -1;
  else
    return 0;
}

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
    ct_alpha_base = ((1 << (10 + ct_alpha_base_shift_bit)) +
                                      (u4LTM_CLIP_TH >> 1)) / u4LTM_CLIP_TH;
  } else {
    ct_alpha_base = 1 << (10 + ct_alpha_base_shift_bit);
  }
  ct_alpha_base = (ct_alpha_base > 1023) ? 1023 : ct_alpha_base;
  u4ALPHA_BASE = ct_alpha_base;
  u4ALPHA_BASE_SHIFT_BIT = ct_alpha_base_shift_bit;
}

void pack_ltms2reg(bool rgbwm_en,
                   ltm_ltms_main_out* fw_output,
                   mtk_cam_uapi_regmap_raw_ltms* hw_reg,
                   mtk_cam_uapi_regmap_raw_ltms* hw_reg_w) {
  uint32_t CLIP_TH_ALPHA_BASE = 0;
  uint32_t CLIP_TH_ALPHA_BASE_SHIFT_BIT = 0;
  transformAlgo2MAXDiv(fw_output->ltms_out.ltm_global_clipping_thd,
                       CLIP_TH_ALPHA_BASE,
                       CLIP_TH_ALPHA_BASE_SHIFT_BIT);

  int32_t bLogEnable = mtk::isphal::GET_PROP(
                                 "vendor.debug.ltm.autoprecheck", 0);
  int32_t CAT_EN = mtk::isphal::GET_PROP(
                                 "vendor.autotesttool.enable", 0);
  hw_reg->LTMS_MAX_DIV.bits.LTMS_CLIP_TH_ALPHA_BASE = CLIP_TH_ALPHA_BASE;
  hw_reg->LTMS_MAX_DIV.bits.LTMS_CLIP_TH_ALPHA_BASE_SHIFT_BIT =
                                              CLIP_TH_ALPHA_BASE_SHIFT_BIT;
  hw_reg->LTMS_BLKHIST_LB.bits.LTMS_BLKHIST_LB =
    fw_output->ltms_out.ltms_blkhist_lb;
  hw_reg->LTMS_BLKHIST_MB.bits.LTMS_BLKHIST_MB =
    fw_output->ltms_out.ltms_blkhist_mb;
  hw_reg->LTMS_BLKHIST_UB.bits.LTMS_BLKHIST_UB =
    fw_output->ltms_out.ltms_blkhist_ub;
  hw_reg->LTMS_BLKHIST_INT.bits.LTMS_BLKHIST_INT1 =
    fw_output->ltms_out.ltms_blkhist_int1;
  hw_reg->LTMS_BLKHIST_INT.bits.LTMS_BLKHIST_INT2 =
    fw_output->ltms_out.ltms_blkhist_int2;
  hw_reg->LTMS_CLIP_TH_CAL.bits.LTMS_CLP_HLTHD =
    fw_output->ltms_out.ltms_clp_hlthd;
  hw_reg->LTMS_CLIP_TH_CAL.bits.LTMS_CLP_STARTBIN =
    fw_output->ltms_out.ltms_clp_startbin;
  hw_reg->LTMS_CLIP_TH_LB.bits.LTMS_CLP_LB =
    fw_output->ltms_out.ltms_clp_lb;
  hw_reg->LTMS_CLIP_TH_HB.bits.LTMS_CLP_HB =
    fw_output->ltms_out.ltms_clp_hb;
  hw_reg->LTMS_GLBHIST_INT.bits.LTMS_GLBHIST_INT =
    fw_output->ltms_out.ltms_glbhist_int;
  hw_reg->LTMS_CFG.bits.LTMS_GAMMA_EN =
    fw_output->ltms_out.ltms_gamma_en;

  INTERPRETER_LOG_IF(bLogEnable, "[auto_precheck] req %d max_div %x "
                    "blkhist_lb %x blkhist_mb %x blkhist_ub %x blkhist_int %x "
                    "clip_th_cal %x clip_th_lb %x clip_th_hb %x glbhist_int %x",
                    fw_output->isp_request_num,
                    hw_reg->LTMS_MAX_DIV.val,
                    hw_reg->LTMS_BLKHIST_LB.val,
                    hw_reg->LTMS_BLKHIST_MB.val,
                    hw_reg->LTMS_BLKHIST_UB.val,
                    hw_reg->LTMS_BLKHIST_INT.val,
                    hw_reg->LTMS_CLIP_TH_CAL.val,
                    hw_reg->LTMS_CLIP_TH_LB.val,
                    hw_reg->LTMS_CLIP_TH_HB.val,
                    hw_reg->LTMS_GLBHIST_INT.val);
  INTERPRETER_LOG_IF(CAT_EN, "[CAT][LTM_MGR] req %d max_div %x "
                    "blkhist_lb %x blkhist_mb %x blkhist_ub %x blkhist_int %x "
                    "clip_th_cal %x clip_th_lb %x clip_th_hb %x glbhist_int %x",
                    fw_output->isp_request_num,
                    hw_reg->LTMS_MAX_DIV.val,
                    hw_reg->LTMS_BLKHIST_LB.val,
                    hw_reg->LTMS_BLKHIST_MB.val,
                    hw_reg->LTMS_BLKHIST_UB.val,
                    hw_reg->LTMS_BLKHIST_INT.val,
                    hw_reg->LTMS_CLIP_TH_CAL.val,
                    hw_reg->LTMS_CLIP_TH_LB.val,
                    hw_reg->LTMS_CLIP_TH_HB.val,
                    hw_reg->LTMS_GLBHIST_INT.val);
  if (rgbwm_en) {
    uint32_t CLIP_TH_ALPHA_BASE = 0;
    uint32_t CLIP_TH_ALPHA_BASE_SHIFT_BIT = 0;
    transformAlgo2MAXDiv(fw_output->ltms_w_out.ltm_global_clipping_thd,
                         CLIP_TH_ALPHA_BASE,
                         CLIP_TH_ALPHA_BASE_SHIFT_BIT);

    hw_reg_w->LTMS_MAX_DIV.bits.LTMS_CLIP_TH_ALPHA_BASE = CLIP_TH_ALPHA_BASE;
    hw_reg_w->LTMS_MAX_DIV.bits.LTMS_CLIP_TH_ALPHA_BASE_SHIFT_BIT =
                                                CLIP_TH_ALPHA_BASE_SHIFT_BIT;
    hw_reg_w->LTMS_BLKHIST_LB.bits.LTMS_BLKHIST_LB =
      fw_output->ltms_w_out.ltms_blkhist_lb;
    hw_reg_w->LTMS_BLKHIST_MB.bits.LTMS_BLKHIST_MB =
      fw_output->ltms_w_out.ltms_blkhist_mb;
    hw_reg_w->LTMS_BLKHIST_UB.bits.LTMS_BLKHIST_UB =
      fw_output->ltms_w_out.ltms_blkhist_ub;
    hw_reg_w->LTMS_BLKHIST_INT.bits.LTMS_BLKHIST_INT1 =
      fw_output->ltms_w_out.ltms_blkhist_int1;
    hw_reg_w->LTMS_BLKHIST_INT.bits.LTMS_BLKHIST_INT2 =
      fw_output->ltms_w_out.ltms_blkhist_int2;
    hw_reg_w->LTMS_CLIP_TH_CAL.bits.LTMS_CLP_HLTHD =
      fw_output->ltms_w_out.ltms_clp_hlthd;
    hw_reg_w->LTMS_CLIP_TH_CAL.bits.LTMS_CLP_STARTBIN =
      fw_output->ltms_w_out.ltms_clp_startbin;
    hw_reg_w->LTMS_CLIP_TH_LB.bits.LTMS_CLP_LB =
      fw_output->ltms_w_out.ltms_clp_lb;
    hw_reg_w->LTMS_CLIP_TH_HB.bits.LTMS_CLP_HB =
      fw_output->ltms_w_out.ltms_clp_hb;
    hw_reg_w->LTMS_GLBHIST_INT.bits.LTMS_GLBHIST_INT =
      fw_output->ltms_w_out.ltms_glbhist_int;
    hw_reg->LTMS_CFG.bits.LTMS_GAMMA_EN =
      fw_output->ltms_w_out.ltms_gamma_en;
  }
  CAT_LOGD("[CAT][TONE_LTMS_REG] ISP_REQ_NUM:%d LTMS_CLIP_TH_ALPHA_BASE:%d "
           "LTMS_CLIP_TH_ALPHA_BASE_SHIFT_BIT:%d LTMS_BLKHIST_LB:%d "
           "LTMS_BLKHIST_MB:%d LTMS_BLKHIST_UB:%d LTMS_BLKHIST_INT1:%d "
           "LTMS_BLKHIST_INT2:%d LTMS_CLP_HLTHD:%d LTMS_CLP_STARTBIN:%d "
           "LTMS_CLP_LB:%d LTMS_CLP_HB:%d LTMS_GLBHIST_INT:%d",
           fw_output->isp_request_num,
           hw_reg->LTMS_MAX_DIV.bits.LTMS_CLIP_TH_ALPHA_BASE,
           hw_reg->LTMS_MAX_DIV.bits.LTMS_CLIP_TH_ALPHA_BASE_SHIFT_BIT,
           hw_reg->LTMS_BLKHIST_LB.bits.LTMS_BLKHIST_LB,
           hw_reg->LTMS_BLKHIST_MB.bits.LTMS_BLKHIST_MB,
           hw_reg->LTMS_BLKHIST_UB.bits.LTMS_BLKHIST_UB,
           hw_reg->LTMS_BLKHIST_INT.bits.LTMS_BLKHIST_INT1,
           hw_reg->LTMS_BLKHIST_INT.bits.LTMS_BLKHIST_INT2,
           hw_reg->LTMS_CLIP_TH_CAL.bits.LTMS_CLP_HLTHD,
           hw_reg->LTMS_CLIP_TH_CAL.bits.LTMS_CLP_STARTBIN,
           hw_reg->LTMS_CLIP_TH_LB.bits.LTMS_CLP_LB,
           hw_reg->LTMS_CLIP_TH_HB.bits.LTMS_CLP_HB,
           hw_reg->LTMS_GLBHIST_INT.bits.LTMS_GLBHIST_INT);
}

void transformAlgo2Curve(uint32_t algo_blx_num_x,
                         uint32_t algo_blx_num_y,
                         uint32_t* pAlgoCurve_p1,
                         REG_R_LTMTC_CURVE* pHWCurve_p1,
                         REG_R_LTMTC_CLP* pHWClp_p1,
                         uint32_t* pAlgoCurve_p2,
                         REG_R_LTMTC_CURVE* pHWCurve_p2,
                         REG_R_LTMTC_CLP* pHWClp_p2) {
  uint32_t blk_num_x = algo_blx_num_x, blk_num_y = algo_blx_num_y;
  uint32_t blk_cnt, hw_curve_ofs, sw_curve_ofs;
  int x = 0, y = 0, k = 0;

  // Before initialization
  if ((blk_num_x == 0) || (blk_num_y == 0)) {
    blk_num_x = LTM_BLK_XNUM_MAX;
    blk_num_y = LTM_BLK_YNUM_MAX;
    INTERPRETER_LOG("Not initialized, use default blk size(%dx%d)",
                    blk_num_x, blk_num_y);
  }

  for (y = 0 ; y < blk_num_y ; y++) {
    for (x = 0 ; x < blk_num_x ; x++) {
      blk_cnt = (y * blk_num_x + x);
      hw_curve_ofs = blk_cnt * (LTM_CURVE_BIN>>1);
      sw_curve_ofs = blk_cnt * LTM_CURVE_BIN;
      for (k = 0 ; k < (LTM_CURVE_BIN>>1) ; k++) {
        // p1
        pHWCurve_p1[hw_curve_ofs + k].bits.LTMTC_TONECURVE_LUT_L =
          pAlgoCurve_p1[sw_curve_ofs + (k << 1)];
        pHWCurve_p1[hw_curve_ofs + k].bits.LTMTC_TONECURVE_LUT_H =
          pAlgoCurve_p1[sw_curve_ofs + (k << 1) + 1];
        // p2
        pHWCurve_p2[hw_curve_ofs + k].bits.LTMTC_TONECURVE_LUT_L =
          pAlgoCurve_p2[sw_curve_ofs + (k << 1)];
        pHWCurve_p2[hw_curve_ofs + k].bits.LTMTC_TONECURVE_LUT_H =
          pAlgoCurve_p2[sw_curve_ofs + (k << 1) + 1];
      }
      // p1
      pHWClp_p1[blk_cnt].bits.LTMTC_TONECURVE_CLP =
        pAlgoCurve_p1[sw_curve_ofs + (LTM_CURVE_BIN-1)];
      // p2
      pHWClp_p2[blk_cnt].bits.LTMTC_TONECURVE_CLP =
        pAlgoCurve_p2[sw_curve_ofs + (LTM_CURVE_BIN-1)];
    }
  }
}

void transformAlgo2CVNode(bool hdr_en,
                          const uint32_t ct,
                          ltm_ltms_main_out* fw_output,
                          mtk_cam_uapi_regmap_raw_ltm* hw_rag) {
  {
    int32_t LTM_INPUT_BIT = 16;
    if (hdr_en) {
      LTM_INPUT_BIT = 22;
    }
    int32_t maxv_bit = 1;
    int32_t cv_bsh = 0;
    while (ct >= (1 << maxv_bit))
        maxv_bit++;
    cv_bsh = maxv_bit - 12;
    cv_bsh = (cv_bsh < 0) ? 0 : cv_bsh;
    if (fw_output->ltm_out.ltm_result.ltm_wgt_log_en) {
        hw_rag->LTM_CLIP_TH.bits.LTM_WGT_BSH = LTM_INPUT_BIT - 12;
    } else {
        hw_rag->LTM_CLIP_TH.bits.LTM_WGT_BSH = cv_bsh;
    }

    hw_rag->LTM_CVNODE_GRP0.bits.LTM_CVNODE_0 =
        static_cast<int>(pow(static_cast<double>(0) / 32.0, 2.2) *
          ct / static_cast<double>(1 << cv_bsh) + 0.5);
    hw_rag->LTM_CVNODE_GRP0.bits.LTM_CVNODE_1 =
        static_cast<int>(pow(static_cast<double>(1) / 32.0, 2.2) *
          ct / static_cast<double>(1 << cv_bsh) + 0.5);
    hw_rag->LTM_CVNODE_GRP1.bits.LTM_CVNODE_2 =
        static_cast<int>(pow(static_cast<double>(2) / 32.0, 2.2) *
          ct / static_cast<double>(1 << cv_bsh) + 0.5);
    hw_rag->LTM_CVNODE_GRP1.bits.LTM_CVNODE_3 =
        static_cast<int>(pow(static_cast<double>(3) / 32.0, 2.2) *
          ct / static_cast<double>(1 << cv_bsh) + 0.5);
    hw_rag->LTM_CVNODE_GRP2.bits.LTM_CVNODE_4 =
        static_cast<int>(pow(static_cast<double>(4) / 32.0, 2.2) *
          ct / static_cast<double>(1 << cv_bsh) + 0.5);
    hw_rag->LTM_CVNODE_GRP2.bits.LTM_CVNODE_5 =
        static_cast<int>(pow(static_cast<double>(5) / 32.0, 2.2) *
          ct / static_cast<double>(1 << cv_bsh) + 0.5);
    hw_rag->LTM_CVNODE_GRP3.bits.LTM_CVNODE_6 =
        static_cast<int>(pow(static_cast<double>(6) / 32.0, 2.2) *
          ct / static_cast<double>(1 << cv_bsh) + 0.5);
    hw_rag->LTM_CVNODE_GRP3.bits.LTM_CVNODE_7 =
        static_cast<int>(pow(static_cast<double>(7) / 32.0, 2.2) *
          ct / static_cast<double>(1 << cv_bsh) + 0.5);
    hw_rag->LTM_CVNODE_GRP4.bits.LTM_CVNODE_8 =
        static_cast<int>(pow(static_cast<double>(8) / 32.0, 2.2) *
          ct / static_cast<double>(1 << cv_bsh) + 0.5);
    hw_rag->LTM_CVNODE_GRP4.bits.LTM_CVNODE_9 =
        static_cast<int>(pow(static_cast<double>(9) / 32.0, 2.2) *
          ct / static_cast<double>(1 << cv_bsh) + 0.5);
    hw_rag->LTM_CVNODE_GRP5.bits.LTM_CVNODE_10 =
        static_cast<int>(pow(static_cast<double>(10) / 32.0, 2.2) *
          ct / static_cast<double>(1 << cv_bsh) + 0.5);
    hw_rag->LTM_CVNODE_GRP5.bits.LTM_CVNODE_11 =
        static_cast<int>(pow(static_cast<double>(11) / 32.0, 2.2) *
          ct / static_cast<double>(1 << cv_bsh) + 0.5);
    hw_rag->LTM_CVNODE_GRP6.bits.LTM_CVNODE_12 =
        static_cast<int>(pow(static_cast<double>(12) / 32.0, 2.2) *
          ct / static_cast<double>(1 << cv_bsh) + 0.5);
    hw_rag->LTM_CVNODE_GRP6.bits.LTM_CVNODE_13 =
        static_cast<int>(pow(static_cast<double>(13) / 32.0, 2.2) *
          ct / static_cast<double>(1 << cv_bsh) + 0.5);
    hw_rag->LTM_CVNODE_GRP7.bits.LTM_CVNODE_14 =
        static_cast<int>(pow(static_cast<double>(14) / 32.0, 2.2) *
          ct / static_cast<double>(1 << cv_bsh) + 0.5);
    hw_rag->LTM_CVNODE_GRP7.bits.LTM_CVNODE_15 =
        static_cast<int>(pow(static_cast<double>(15) / 32.0, 2.2) *
          ct / static_cast<double>(1 << cv_bsh) + 0.5);
    hw_rag->LTM_CVNODE_GRP8.bits.LTM_CVNODE_16 =
        static_cast<int>(pow(static_cast<double>(16) / 32.0, 2.2) *
          ct / static_cast<double>(1 << cv_bsh) + 0.5);
    hw_rag->LTM_CVNODE_GRP8.bits.LTM_CVNODE_17 =
        static_cast<int>(pow(static_cast<double>(17) / 32.0, 2.2) *
          ct / static_cast<double>(1 << cv_bsh) + 0.5);
    hw_rag->LTM_CVNODE_GRP9.bits.LTM_CVNODE_18 =
        static_cast<int>(pow(static_cast<double>(18) / 32.0, 2.2) *
          ct / static_cast<double>(1 << cv_bsh) + 0.5);
    hw_rag->LTM_CVNODE_GRP9.bits.LTM_CVNODE_19 =
        static_cast<int>(pow(static_cast<double>(19) / 32.0, 2.2) *
          ct / static_cast<double>(1 << cv_bsh) + 0.5);
    hw_rag->LTM_CVNODE_GRP10.bits.LTM_CVNODE_20 =
        static_cast<int>(pow(static_cast<double>(20) / 32.0, 2.2) *
          ct / static_cast<double>(1 << cv_bsh) + 0.5);
    hw_rag->LTM_CVNODE_GRP10.bits.LTM_CVNODE_21 =
        static_cast<int>(pow(static_cast<double>(21) / 32.0, 2.2) *
          ct / static_cast<double>(1 << cv_bsh) + 0.5);
    hw_rag->LTM_CVNODE_GRP11.bits.LTM_CVNODE_22 =
        static_cast<int>(pow(static_cast<double>(22) / 32.0, 2.2) *
          ct / static_cast<double>(1 << cv_bsh) + 0.5);
    hw_rag->LTM_CVNODE_GRP11.bits.LTM_CVNODE_23 =
        static_cast<int>(pow(static_cast<double>(23) / 32.0, 2.2) *
          ct / static_cast<double>(1 << cv_bsh) + 0.5);
    hw_rag->LTM_CVNODE_GRP12.bits.LTM_CVNODE_24 =
        static_cast<int>(pow(static_cast<double>(24) / 32.0, 2.2) *
          ct / static_cast<double>(1 << cv_bsh) + 0.5);
    hw_rag->LTM_CVNODE_GRP12.bits.LTM_CVNODE_25 =
        static_cast<int>(pow(static_cast<double>(25) / 32.0, 2.2) *
          ct / static_cast<double>(1 << cv_bsh) + 0.5);
    hw_rag->LTM_CVNODE_GRP13.bits.LTM_CVNODE_26 =
        static_cast<int>(pow(static_cast<double>(26) / 32.0, 2.2) *
          ct / static_cast<double>(1 << cv_bsh) + 0.5);
    hw_rag->LTM_CVNODE_GRP13.bits.LTM_CVNODE_27 =
        static_cast<int>(pow(static_cast<double>(27) / 32.0, 2.2) *
          ct / static_cast<double>(1 << cv_bsh) + 0.5);
    hw_rag->LTM_CVNODE_GRP14.bits.LTM_CVNODE_28 =
        static_cast<int>(pow(static_cast<double>(28) / 32.0, 2.2) *
          ct / static_cast<double>(1 << cv_bsh) + 0.5);
    hw_rag->LTM_CVNODE_GRP14.bits.LTM_CVNODE_29 =
        static_cast<int>(pow(static_cast<double>(29) / 32.0, 2.2) *
          ct / static_cast<double>(1 << cv_bsh) + 0.5);
    hw_rag->LTM_CVNODE_GRP15.bits.LTM_CVNODE_30 =
        static_cast<int>(pow(static_cast<double>(30) / 32.0, 2.2) *
          ct / static_cast<double>(1 << cv_bsh) + 0.5);
    hw_rag->LTM_CVNODE_GRP15.bits.LTM_CVNODE_31 =
        static_cast<int>(pow(static_cast<double>(31) / 32.0, 2.2) *
          ct / static_cast<double>(1 << cv_bsh) + 0.5);
    hw_rag->LTM_CVNODE_GRP16.bits.LTM_CVNODE_32 =
        static_cast<int>(pow(static_cast<double>(32) / 32.0, 2.2) *
          ct / static_cast<double>(1 << cv_bsh) + 0.5);
  }
}

void pack_ltm2reg(bool rgbwm_en, bool hdr_en,
                  const uint32_t p2_ct,
                  const uint32_t p2_ct_w,
                  const int32_t ActWinXStart,
                  const int32_t ActWinXEnd,
                  const int32_t ActWinYStart,
                  const int32_t ActWinYEnd,
                  ltm_ltms_main_out* fw_output,
                  mtk_cam_uapi_regmap_raw_ltm* hw_rag_p1,
                  mtk_cam_uapi_regmap_raw_ltm* hw_reg_p2,
                  mtk_cam_uapi_regmap_raw_ltm* hw_rag_p1_w,
                  mtk_cam_uapi_regmap_raw_ltm* hw_reg_p2_w) {
  int32_t bLogEnable = mtk::isphal::GET_PROP(
                                 "vendor.debug.ltm.autoprecheck", 0);
  hw_rag_p1->LTM_CTRL.bits.LTM_GAMMA_EN =
    fw_output->ltm_out.ltm_result.ltm_gamma_en;
  hw_rag_p1->LTM_CTRL.bits.LTM_CURVE_CP_MODE =
    fw_output->ltm_out.ltm_result.ltm_curve_mode;
  hw_rag_p1->LTM_BLK_NUM.bits.LTM_BLK_X_NUM =
    fw_output->ltm_out.ltm_result.ltm_blk_x_num;
  hw_rag_p1->LTM_BLK_NUM.bits.LTM_BLK_Y_NUM =
    fw_output->ltm_out.ltm_result.ltm_blk_y_num;
  hw_rag_p1->LTM_CLIP.bits.LTM_GAIN_TH =
    fw_output->ltm_out.ltm_result.ltm_gain_th;
  hw_rag_p1->LTM_CFG.bits.LTM_LTM_ENGINE_EN = 1;  // SW Class 5
  hw_rag_p1->LTM_CFG.bits.LTM_LTM_CG_DISABLE = 0;  // SW Class 5
  hw_rag_p1->LTM_CFG.bits.LTM_CHKSUM_EN = 0;  // SW Class 5
  hw_rag_p1->LTM_CFG.bits.LTM_CHKSUM_SEL = 0;  // SW Class 5
  hw_rag_p1->LTM_GAIN_MAP.bits.LTM_MAP_LOG_EN =
    fw_output->ltm_out.ltm_result.ltm_map_log_en;
  hw_rag_p1->LTM_GAIN_MAP.bits.LTM_WGT_LOG_EN =
    fw_output->ltm_out.ltm_result.ltm_wgt_log_en;
  hw_rag_p1->LTM_GAIN_MAP.bits.LTM_NONTRAN_MAP_TYPE =
    fw_output->ltm_out.ltm_result.ltm_montran_map_type;
  hw_rag_p1->LTM_GAIN_MAP.bits.LTM_TRAN_MAP_TYPE =
    fw_output->ltm_out.ltm_result.ltm_tran_map_type;
  hw_rag_p1->LTM_GAIN_MAP.bits.LTM_TRAN_WGT_TYPE =
    fw_output->ltm_out.ltm_result.ltm_tran_wgt_type;
  hw_rag_p1->LTM_GAIN_MAP.bits.LTM_TRAN_WGT =
    fw_output->ltm_out.ltm_result.ltm_tran_wgt;
  hw_rag_p1->LTM_GAIN_MAP.bits.LTM_RANGE_SCL =
    fw_output->ltm_out.ltm_result.ltm_range_scl;
  hw_rag_p1->LTM_OUT_STR.bits.LTM_OUT_STR = 16;  // SW Class 5
  // AE Debug Use settings from ae_info
  hw_rag_p1->LTM_ACT_WIN_X.bits.LTM_ACT_WIN_X_START = ActWinXStart;
  hw_rag_p1->LTM_ACT_WIN_X.bits.LTM_ACT_WIN_X_END = ActWinXEnd;
  hw_rag_p1->LTM_ACT_WIN_Y.bits.LTM_ACT_WIN_Y_START = ActWinYStart;
  hw_rag_p1->LTM_ACT_WIN_Y.bits.LTM_ACT_WIN_Y_END = ActWinYEnd;

  // Copy p1 / p2 same part
  memcpy(hw_reg_p2, hw_rag_p1, sizeof(mtk_cam_uapi_regmap_raw_ltm));

  // P1 CT Transform
  {
    uint32_t CLIP_TH_ALPHA_BASE, CLIP_TH_ALPHA_BASE_SHIFT_BIT;
    transformAlgo2MAXDiv(fw_output->ltm_out.ltm_result.ltm_clipping_thd_sw,
                         CLIP_TH_ALPHA_BASE,
                         CLIP_TH_ALPHA_BASE_SHIFT_BIT);
    hw_rag_p1->LTM_MAX_DIV.bits.LTM_CLIP_TH_ALPHA_BASE =
      CLIP_TH_ALPHA_BASE;
    hw_rag_p1->LTM_MAX_DIV.bits.LTM_CLIP_TH_ALPHA_BASE_SHIFT_BIT =
      CLIP_TH_ALPHA_BASE_SHIFT_BIT;

    transformAlgo2CVNode(hdr_en,
                         fw_output->ltm_out.ltm_result.ltm_clipping_thd_hw,
                         fw_output,
                         hw_rag_p1);
    hw_rag_p1->LTM_CLIP_TH.bits.LTM_CLIP_TH =
      fw_output->ltm_out.ltm_result.ltm_clipping_thd_hw;
  }
  // P2 CT Transform
  {
    uint32_t CLIP_TH_ALPHA_BASE, CLIP_TH_ALPHA_BASE_SHIFT_BIT;
    transformAlgo2MAXDiv(p2_ct,
                         CLIP_TH_ALPHA_BASE,
                         CLIP_TH_ALPHA_BASE_SHIFT_BIT);
    hw_reg_p2->LTM_MAX_DIV.bits.LTM_CLIP_TH_ALPHA_BASE =
      CLIP_TH_ALPHA_BASE;
    hw_reg_p2->LTM_MAX_DIV.bits.LTM_CLIP_TH_ALPHA_BASE_SHIFT_BIT =
      CLIP_TH_ALPHA_BASE_SHIFT_BIT;
    transformAlgo2CVNode(hdr_en,
                         p2_ct,
                         fw_output,
                         hw_reg_p2);
    hw_reg_p2->LTM_CLIP_TH.bits.LTM_CLIP_TH = p2_ct;
  }

  // P1 / P2 Curve
  transformAlgo2Curve(fw_output->ltm_out.ltm_result.ltm_blk_x_num,
    fw_output->ltm_out.ltm_result.ltm_blk_y_num,
    fw_output->ltm_out.ltm_result.ltm_tone_curve,
    hw_rag_p1->LTMTC_CURVE, hw_rag_p1->LTMTC_CLP,
    fw_output->ltm_out.ltm_result.ltm_target_tone_curve,
    hw_reg_p2->LTMTC_CURVE, hw_reg_p2->LTMTC_CLP);

  INTERPRETER_LOG_IF(bLogEnable, "[auto_precheck] req %d max_div %x clip_th %x "
                    "cvnode_grp0 %x cvnode_grp1 %x cvnode_grp2 %x "
                    "cvnode_grp3 %x cvnode_grp4 %x cvnode_grp5 %x "
                    "cvnode_grp6 %x cvnode_grp7 %x cvnode_grp8 %x "
                    "cvnode_grp9 %x cvnode_grp10 %x cvnode_grp11 %x "
                    "cvnode_grp12 %x cvnode_grp13 %x cvnode_grp14 %x "
                    "cvnode_grp15 %x cvnode_grp16 %x ctrl %x blk_num %x "
                    "clip %x cfg %x clip_th %x gain_map %x out_str %x "
                    "act_win_x %x act_win_y %x",
                    fw_output->isp_request_num,
                    hw_rag_p1->LTM_MAX_DIV.val,
                    hw_rag_p1->LTM_CLIP_TH.val,
                    hw_rag_p1->LTM_CVNODE_GRP0.val,
                    hw_rag_p1->LTM_CVNODE_GRP1.val,
                    hw_rag_p1->LTM_CVNODE_GRP2.val,
                    hw_rag_p1->LTM_CVNODE_GRP3.val,
                    hw_rag_p1->LTM_CVNODE_GRP4.val,
                    hw_rag_p1->LTM_CVNODE_GRP5.val,
                    hw_rag_p1->LTM_CVNODE_GRP6.val,
                    hw_rag_p1->LTM_CVNODE_GRP7.val,
                    hw_rag_p1->LTM_CVNODE_GRP8.val,
                    hw_rag_p1->LTM_CVNODE_GRP9.val,
                    hw_rag_p1->LTM_CVNODE_GRP10.val,
                    hw_rag_p1->LTM_CVNODE_GRP11.val,
                    hw_rag_p1->LTM_CVNODE_GRP12.val,
                    hw_rag_p1->LTM_CVNODE_GRP13.val,
                    hw_rag_p1->LTM_CVNODE_GRP14.val,
                    hw_rag_p1->LTM_CVNODE_GRP15.val,
                    hw_rag_p1->LTM_CVNODE_GRP16.val,
                    hw_rag_p1->LTM_CTRL.val,
                    hw_rag_p1->LTM_BLK_NUM.val,
                    hw_rag_p1->LTM_CLIP.val,
                    hw_rag_p1->LTM_CFG.val,
                    hw_rag_p1->LTM_CLIP_TH.val,
                    hw_rag_p1->LTM_GAIN_MAP.val,
                    hw_rag_p1->LTM_OUT_STR.val,
                    hw_rag_p1->LTM_ACT_WIN_X.val,
                    hw_rag_p1->LTM_ACT_WIN_Y.val);
  if (rgbwm_en) {
    hw_rag_p1_w->LTM_CTRL.bits.LTM_GAMMA_EN =
      fw_output->ltm_w_out.ltm_result.ltm_gamma_en;
    hw_rag_p1_w->LTM_CTRL.bits.LTM_CURVE_CP_MODE =
      fw_output->ltm_w_out.ltm_result.ltm_curve_mode;
    hw_rag_p1_w->LTM_BLK_NUM.bits.LTM_BLK_X_NUM =
      fw_output->ltm_w_out.ltm_result.ltm_blk_x_num;
    hw_rag_p1_w->LTM_BLK_NUM.bits.LTM_BLK_Y_NUM =
      fw_output->ltm_w_out.ltm_result.ltm_blk_y_num;
    hw_rag_p1_w->LTM_CLIP.bits.LTM_GAIN_TH =
      fw_output->ltm_w_out.ltm_result.ltm_gain_th;
    hw_rag_p1_w->LTM_CFG.bits.LTM_LTM_ENGINE_EN = 1;  // SW Class 5
    hw_rag_p1_w->LTM_CFG.bits.LTM_LTM_CG_DISABLE = 0;  // SW Class 5
    hw_rag_p1_w->LTM_CFG.bits.LTM_CHKSUM_EN = 0;  // SW Class 5
    hw_rag_p1_w->LTM_CFG.bits.LTM_CHKSUM_SEL = 0;  // SW Class 5
    hw_rag_p1_w->LTM_GAIN_MAP.bits.LTM_MAP_LOG_EN =
      fw_output->ltm_w_out.ltm_result.ltm_map_log_en;
    hw_rag_p1_w->LTM_GAIN_MAP.bits.LTM_WGT_LOG_EN =
      fw_output->ltm_w_out.ltm_result.ltm_wgt_log_en;
    hw_rag_p1_w->LTM_GAIN_MAP.bits.LTM_NONTRAN_MAP_TYPE =
      fw_output->ltm_w_out.ltm_result.ltm_montran_map_type;
    hw_rag_p1_w->LTM_GAIN_MAP.bits.LTM_TRAN_MAP_TYPE =
      fw_output->ltm_w_out.ltm_result.ltm_tran_map_type;
    hw_rag_p1_w->LTM_GAIN_MAP.bits.LTM_TRAN_WGT_TYPE =
      fw_output->ltm_w_out.ltm_result.ltm_tran_wgt_type;
    hw_rag_p1_w->LTM_GAIN_MAP.bits.LTM_TRAN_WGT =
      fw_output->ltm_w_out.ltm_result.ltm_tran_wgt;
    hw_rag_p1_w->LTM_GAIN_MAP.bits.LTM_RANGE_SCL =
      fw_output->ltm_w_out.ltm_result.ltm_range_scl;
    hw_rag_p1_w->LTM_OUT_STR.bits.LTM_OUT_STR = 16;  // SW Class 5
    // AE Debug Use settings from ae_info
    hw_rag_p1_w->LTM_ACT_WIN_X.bits.LTM_ACT_WIN_X_START = ActWinXStart;
    hw_rag_p1_w->LTM_ACT_WIN_X.bits.LTM_ACT_WIN_X_END = ActWinXEnd;
    hw_rag_p1_w->LTM_ACT_WIN_Y.bits.LTM_ACT_WIN_Y_START = ActWinYStart;
    hw_rag_p1_w->LTM_ACT_WIN_Y.bits.LTM_ACT_WIN_Y_END = ActWinYEnd;

    // Copy p1 / p2 same part
    memcpy(hw_reg_p2_w, hw_rag_p1_w, sizeof(mtk_cam_uapi_regmap_raw_ltm));

    // P1 CT Transform
    {
      uint32_t CLIP_TH_ALPHA_BASE, CLIP_TH_ALPHA_BASE_SHIFT_BIT;
      transformAlgo2MAXDiv(fw_output->ltm_w_out.ltm_result.ltm_clipping_thd_sw,
                           CLIP_TH_ALPHA_BASE,
                           CLIP_TH_ALPHA_BASE_SHIFT_BIT);
      hw_rag_p1_w->LTM_MAX_DIV.bits.LTM_CLIP_TH_ALPHA_BASE =
        CLIP_TH_ALPHA_BASE;
      hw_rag_p1_w->LTM_MAX_DIV.bits.LTM_CLIP_TH_ALPHA_BASE_SHIFT_BIT =
        CLIP_TH_ALPHA_BASE_SHIFT_BIT;

      transformAlgo2CVNode(hdr_en,
                           fw_output->ltm_w_out.ltm_result.ltm_clipping_thd_hw,
                           fw_output,
                           hw_rag_p1_w);
      hw_rag_p1_w->LTM_CLIP_TH.bits.LTM_CLIP_TH =
        fw_output->ltm_w_out.ltm_result.ltm_clipping_thd_hw;
    }
    // P2 CT Transform
    {
      uint32_t CLIP_TH_ALPHA_BASE, CLIP_TH_ALPHA_BASE_SHIFT_BIT;
      transformAlgo2MAXDiv(p2_ct_w,
                           CLIP_TH_ALPHA_BASE,
                           CLIP_TH_ALPHA_BASE_SHIFT_BIT);
      hw_reg_p2_w->LTM_MAX_DIV.bits.LTM_CLIP_TH_ALPHA_BASE =
        CLIP_TH_ALPHA_BASE;
      hw_reg_p2_w->LTM_MAX_DIV.bits.LTM_CLIP_TH_ALPHA_BASE_SHIFT_BIT =
        CLIP_TH_ALPHA_BASE_SHIFT_BIT;
      transformAlgo2CVNode(hdr_en,
                           p2_ct_w,
                           fw_output,
                           hw_reg_p2_w);
      hw_reg_p2_w->LTM_CLIP_TH.bits.LTM_CLIP_TH = p2_ct_w;
    }

    // P1 / P2 Curve
    transformAlgo2Curve(fw_output->ltm_w_out.ltm_result.ltm_blk_x_num,
      fw_output->ltm_w_out.ltm_result.ltm_blk_y_num,
      fw_output->ltm_w_out.ltm_result.ltm_tone_curve,
      hw_rag_p1_w->LTMTC_CURVE, hw_rag_p1_w->LTMTC_CLP,
      fw_output->ltm_w_out.ltm_result.ltm_target_tone_curve,
      hw_reg_p2_w->LTMTC_CURVE, hw_reg_p2_w->LTMTC_CLP);
  }
  CAT_LOGD("[CAT][TONE_LTM_REG] ISP_REQ_NUM:%d LTM_CLIP_TH_ALPHA_BASE:%d "
           "LTM_CLIP_TH_ALPHA_BASE_SHIFT_BIT:%d LTM_CLIP_TH:%d LTM_WGT_BSH:%d "
           "LTM_CVNODE_0:%d LTM_CVNODE_1:%d LTM_CVNODE_2:%d "
           "LTM_CVNODE_3:%d LTM_CVNODE_4:%d LTM_CVNODE_5:%d "
           "LTM_CVNODE_6:%d LTM_CVNODE_7:%d LTM_CVNODE_8:%d "
           "LTM_CVNODE_9:%d LTM_CVNODE_10:%d LTM_CVNODE_11:%d "
           "LTM_CVNODE_12:%d LTM_CVNODE_13:%d LTM_CVNODE_14:%d "
           "LTM_CVNODE_15:%d LTM_CVNODE_16:%d LTM_CVNODE_17:%d "
           "LTM_CVNODE_18:%d LTM_CVNODE_19:%d LTM_CVNODE_20:%d "
           "LTM_CVNODE_21:%d LTM_CVNODE_22:%d LTM_CVNODE_23:%d "
           "LTM_CVNODE_24:%d LTM_CVNODE_25:%d LTM_CVNODE_26:%d "
           "LTM_CVNODE_27:%d LTM_CVNODE_28:%d LTM_CVNODE_29:%d "
           "LTM_CVNODE_30:%d LTM_CVNODE_31:%d LTM_CVNODE_32:%d ",
           fw_output->isp_request_num,
           hw_rag_p1->LTM_MAX_DIV.bits.LTM_CLIP_TH_ALPHA_BASE,
           hw_rag_p1->LTM_MAX_DIV.bits.LTM_CLIP_TH_ALPHA_BASE_SHIFT_BIT,
           hw_rag_p1->LTM_CLIP_TH.bits.LTM_CLIP_TH,
           hw_rag_p1->LTM_CLIP_TH.bits.LTM_WGT_BSH,
           hw_rag_p1->LTM_CVNODE_GRP0.bits.LTM_CVNODE_0,
           hw_rag_p1->LTM_CVNODE_GRP0.bits.LTM_CVNODE_1,
           hw_rag_p1->LTM_CVNODE_GRP1.bits.LTM_CVNODE_2,
           hw_rag_p1->LTM_CVNODE_GRP1.bits.LTM_CVNODE_3,
           hw_rag_p1->LTM_CVNODE_GRP2.bits.LTM_CVNODE_4,
           hw_rag_p1->LTM_CVNODE_GRP2.bits.LTM_CVNODE_5,
           hw_rag_p1->LTM_CVNODE_GRP3.bits.LTM_CVNODE_6,
           hw_rag_p1->LTM_CVNODE_GRP3.bits.LTM_CVNODE_7,
           hw_rag_p1->LTM_CVNODE_GRP4.bits.LTM_CVNODE_8,
           hw_rag_p1->LTM_CVNODE_GRP4.bits.LTM_CVNODE_9,
           hw_rag_p1->LTM_CVNODE_GRP5.bits.LTM_CVNODE_10,
           hw_rag_p1->LTM_CVNODE_GRP5.bits.LTM_CVNODE_11,
           hw_rag_p1->LTM_CVNODE_GRP6.bits.LTM_CVNODE_12,
           hw_rag_p1->LTM_CVNODE_GRP6.bits.LTM_CVNODE_13,
           hw_rag_p1->LTM_CVNODE_GRP7.bits.LTM_CVNODE_14,
           hw_rag_p1->LTM_CVNODE_GRP7.bits.LTM_CVNODE_15,
           hw_rag_p1->LTM_CVNODE_GRP8.bits.LTM_CVNODE_16,
           hw_rag_p1->LTM_CVNODE_GRP8.bits.LTM_CVNODE_17,
           hw_rag_p1->LTM_CVNODE_GRP9.bits.LTM_CVNODE_18,
           hw_rag_p1->LTM_CVNODE_GRP9.bits.LTM_CVNODE_19,
           hw_rag_p1->LTM_CVNODE_GRP10.bits.LTM_CVNODE_20,
           hw_rag_p1->LTM_CVNODE_GRP10.bits.LTM_CVNODE_21,
           hw_rag_p1->LTM_CVNODE_GRP11.bits.LTM_CVNODE_22,
           hw_rag_p1->LTM_CVNODE_GRP11.bits.LTM_CVNODE_23,
           hw_rag_p1->LTM_CVNODE_GRP12.bits.LTM_CVNODE_24,
           hw_rag_p1->LTM_CVNODE_GRP12.bits.LTM_CVNODE_25,
           hw_rag_p1->LTM_CVNODE_GRP13.bits.LTM_CVNODE_26,
           hw_rag_p1->LTM_CVNODE_GRP13.bits.LTM_CVNODE_27,
           hw_rag_p1->LTM_CVNODE_GRP14.bits.LTM_CVNODE_28,
           hw_rag_p1->LTM_CVNODE_GRP14.bits.LTM_CVNODE_29,
           hw_rag_p1->LTM_CVNODE_GRP15.bits.LTM_CVNODE_30,
           hw_rag_p1->LTM_CVNODE_GRP15.bits.LTM_CVNODE_31,
           hw_rag_p1->LTM_CVNODE_GRP16.bits.LTM_CVNODE_32);
  CAT_LOGD("[CAT][TONE_LTM_REG] LTM_GAMMA_EN:%d LTM_CURVE_CP_MODE:%d "
           "LTM_BLK_X_NUM:%d LTM_BLK_Y_NUM:%d "
           "LTM_GAIN_TH:%d LTM_LTM_ENGINE_EN:%d LTM_LTM_CG_DISABLE:%d "
           "LTM_CHKSUM_EN:%d LTM_CHKSUM_SEL:%d LTM_MAP_LOG_EN:%d "
           "LTM_WGT_LOG_EN:%d LTM_NONTRAN_MAP_TYPE:%d LTM_TRAN_MAP_TYPE:%d "
           "LTM_TRAN_WGT_TYPE:%d LTM_TRAN_WGT:%d LTM_RANGE_SCL:%d "
           "LTM_OUT_STR:%d LTM_ACT_WIN_X_START:%d LTM_ACT_WIN_X_END:%d "
           "LTM_ACT_WIN_Y_START:%d LTM_ACT_WIN_Y_END:%d ",
           hw_rag_p1->LTM_CTRL.bits.LTM_GAMMA_EN,
           hw_rag_p1->LTM_CTRL.bits.LTM_CURVE_CP_MODE,
           hw_rag_p1->LTM_BLK_NUM.bits.LTM_BLK_X_NUM,
           hw_rag_p1->LTM_BLK_NUM.bits.LTM_BLK_Y_NUM,
           hw_rag_p1->LTM_CLIP.bits.LTM_GAIN_TH,
           hw_rag_p1->LTM_CFG.bits.LTM_LTM_ENGINE_EN,
           hw_rag_p1->LTM_CFG.bits.LTM_LTM_CG_DISABLE,
           hw_rag_p1->LTM_CFG.bits.LTM_CHKSUM_EN,
           hw_rag_p1->LTM_CFG.bits.LTM_CHKSUM_SEL,
           hw_rag_p1->LTM_GAIN_MAP.bits.LTM_MAP_LOG_EN,
           hw_rag_p1->LTM_GAIN_MAP.bits.LTM_WGT_LOG_EN,
           hw_rag_p1->LTM_GAIN_MAP.bits.LTM_NONTRAN_MAP_TYPE,
           hw_rag_p1->LTM_GAIN_MAP.bits.LTM_TRAN_MAP_TYPE,
           hw_rag_p1->LTM_GAIN_MAP.bits.LTM_TRAN_WGT_TYPE,
           hw_rag_p1->LTM_GAIN_MAP.bits.LTM_TRAN_WGT,
           hw_rag_p1->LTM_GAIN_MAP.bits.LTM_RANGE_SCL,
           hw_rag_p1->LTM_OUT_STR.bits.LTM_OUT_STR,
           hw_rag_p1->LTM_ACT_WIN_X.bits.LTM_ACT_WIN_X_START,
           hw_rag_p1->LTM_ACT_WIN_X.bits.LTM_ACT_WIN_X_END,
           hw_rag_p1->LTM_ACT_WIN_Y.bits.LTM_ACT_WIN_Y_START,
           hw_rag_p1->LTM_ACT_WIN_Y.bits.LTM_ACT_WIN_Y_END);
}

}  // namespace v1_0
}  // namespace isphal
}  // namespace mtk
