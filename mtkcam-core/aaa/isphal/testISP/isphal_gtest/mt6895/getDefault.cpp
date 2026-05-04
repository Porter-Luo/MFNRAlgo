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

#include <aaa/isphal/testISP/getDefault.h>

#include <aaa/isphal/testISP/LSC_TABLE.h>
#include <aaa/isphal/testISP/LTM_CURVE_10_8.h>

// C++ std
#include <memory>

void getFakeAE(struct mtk_cam_uapi_meta_raw_stats_cfg* meta_p1) {
  meta_p1->ae_awb_enable = 0x1;
  meta_p1->ae_param.pixel_hist_win_cfg_le[0].hist_en = 0x1;
  meta_p1->ae_param.pixel_hist_win_cfg_le[0].hist_opt = 0x3;
  meta_p1->ae_param.pixel_hist_win_cfg_le[0].hist_bin = 0x4;
  meta_p1->ae_param.pixel_hist_win_cfg_le[0].hist_y_hi = 0xc2f;
  meta_p1->ae_param.pixel_hist_win_cfg_le[0].hist_y_low = 0x0;
  meta_p1->ae_param.pixel_hist_win_cfg_le[0].hist_x_hi = 0x106f;
  meta_p1->ae_param.pixel_hist_win_cfg_le[0].hist_x_low = 0x0;
  meta_p1->ae_param.pixel_hist_win_cfg_le[1].hist_en = 0x1;
  meta_p1->ae_param.pixel_hist_win_cfg_le[1].hist_opt = 0x0;
  meta_p1->ae_param.pixel_hist_win_cfg_le[1].hist_bin = 0x4;
  meta_p1->ae_param.pixel_hist_win_cfg_le[1].hist_y_hi = 0xc2f;
  meta_p1->ae_param.pixel_hist_win_cfg_le[1].hist_y_low = 0x0;
  meta_p1->ae_param.pixel_hist_win_cfg_le[1].hist_x_hi = 0x106f;
  meta_p1->ae_param.pixel_hist_win_cfg_le[1].hist_x_low = 0x0;
  meta_p1->ae_param.pixel_hist_win_cfg_le[2].hist_en = 0x1;
  meta_p1->ae_param.pixel_hist_win_cfg_le[2].hist_opt = 0x1;
  meta_p1->ae_param.pixel_hist_win_cfg_le[2].hist_bin = 0x4;
  meta_p1->ae_param.pixel_hist_win_cfg_le[2].hist_y_hi = 0xc2f;
  meta_p1->ae_param.pixel_hist_win_cfg_le[2].hist_y_low = 0x0;
  meta_p1->ae_param.pixel_hist_win_cfg_le[2].hist_x_hi = 0x106f;
  meta_p1->ae_param.pixel_hist_win_cfg_le[2].hist_x_low = 0x0;
  meta_p1->ae_param.pixel_hist_win_cfg_le[3].hist_en = 0x1;
  meta_p1->ae_param.pixel_hist_win_cfg_le[3].hist_opt = 0x2;
  meta_p1->ae_param.pixel_hist_win_cfg_le[3].hist_bin = 0x4;
  meta_p1->ae_param.pixel_hist_win_cfg_le[3].hist_y_hi = 0xc2f;
  meta_p1->ae_param.pixel_hist_win_cfg_le[3].hist_y_low = 0x0;
  meta_p1->ae_param.pixel_hist_win_cfg_le[3].hist_x_hi = 0x106f;
  meta_p1->ae_param.pixel_hist_win_cfg_le[3].hist_x_low = 0x0;
  meta_p1->ae_param.pixel_hist_win_cfg_le[4].hist_en = 0x1;
  meta_p1->ae_param.pixel_hist_win_cfg_le[4].hist_opt = 0x4;
  meta_p1->ae_param.pixel_hist_win_cfg_le[4].hist_bin = 0x4;
  meta_p1->ae_param.pixel_hist_win_cfg_le[4].hist_y_hi = 0xc2f;
  meta_p1->ae_param.pixel_hist_win_cfg_le[4].hist_y_low = 0x0;
  meta_p1->ae_param.pixel_hist_win_cfg_le[4].hist_x_hi = 0x106f;
  meta_p1->ae_param.pixel_hist_win_cfg_le[4].hist_x_low = 0x0;
  meta_p1->ae_param.pixel_hist_win_cfg_le[5].hist_en = 0x1;
  meta_p1->ae_param.pixel_hist_win_cfg_le[5].hist_opt = 0x4;
  meta_p1->ae_param.pixel_hist_win_cfg_le[5].hist_bin = 0x4;
  meta_p1->ae_param.pixel_hist_win_cfg_le[5].hist_y_hi = 0x923;
  meta_p1->ae_param.pixel_hist_win_cfg_le[5].hist_y_low = 0x30b;
  meta_p1->ae_param.pixel_hist_win_cfg_le[5].hist_x_hi = 0xc53;
  meta_p1->ae_param.pixel_hist_win_cfg_le[5].hist_x_low = 0x41b;
  meta_p1->ae_param.pixel_hist_win_cfg_se[0].hist_en = 0x1;
  meta_p1->ae_param.pixel_hist_win_cfg_se[0].hist_opt = 0x3;
  meta_p1->ae_param.pixel_hist_win_cfg_se[0].hist_bin = 0x1;
  meta_p1->ae_param.pixel_hist_win_cfg_se[0].hist_y_hi = 0xc2f;
  meta_p1->ae_param.pixel_hist_win_cfg_se[0].hist_y_low = 0x0;
  meta_p1->ae_param.pixel_hist_win_cfg_se[0].hist_x_hi = 0x106f;
  meta_p1->ae_param.pixel_hist_win_cfg_se[0].hist_x_low = 0x0;
  meta_p1->ae_param.pixel_hist_win_cfg_se[1].hist_en = 0x1;
  meta_p1->ae_param.pixel_hist_win_cfg_se[1].hist_opt = 0x0;
  meta_p1->ae_param.pixel_hist_win_cfg_se[1].hist_bin = 0x1;
  meta_p1->ae_param.pixel_hist_win_cfg_se[1].hist_y_hi = 0xc2f;
  meta_p1->ae_param.pixel_hist_win_cfg_se[1].hist_y_low = 0x0;
  meta_p1->ae_param.pixel_hist_win_cfg_se[1].hist_x_hi = 0x106f;
  meta_p1->ae_param.pixel_hist_win_cfg_se[1].hist_x_low = 0x0;
  meta_p1->ae_param.pixel_hist_win_cfg_se[2].hist_en = 0x1;
  meta_p1->ae_param.pixel_hist_win_cfg_se[2].hist_opt = 0x1;
  meta_p1->ae_param.pixel_hist_win_cfg_se[2].hist_bin = 0x1;
  meta_p1->ae_param.pixel_hist_win_cfg_se[2].hist_y_hi = 0xc2f;
  meta_p1->ae_param.pixel_hist_win_cfg_se[2].hist_y_low = 0x0;
  meta_p1->ae_param.pixel_hist_win_cfg_se[2].hist_x_hi = 0x106f;
  meta_p1->ae_param.pixel_hist_win_cfg_se[2].hist_x_low = 0x0;
  meta_p1->ae_param.pixel_hist_win_cfg_se[3].hist_en = 0x1;
  meta_p1->ae_param.pixel_hist_win_cfg_se[3].hist_opt = 0x2;
  meta_p1->ae_param.pixel_hist_win_cfg_se[3].hist_bin = 0x1;
  meta_p1->ae_param.pixel_hist_win_cfg_se[3].hist_y_hi = 0xc2f;
  meta_p1->ae_param.pixel_hist_win_cfg_se[3].hist_y_low = 0x0;
  meta_p1->ae_param.pixel_hist_win_cfg_se[3].hist_x_hi = 0x106f;
  meta_p1->ae_param.pixel_hist_win_cfg_se[3].hist_x_low = 0x0;
  meta_p1->ae_param.pixel_hist_win_cfg_se[4].hist_en = 0x1;
  meta_p1->ae_param.pixel_hist_win_cfg_se[4].hist_opt = 0x4;
  meta_p1->ae_param.pixel_hist_win_cfg_se[4].hist_bin = 0x1;
  meta_p1->ae_param.pixel_hist_win_cfg_se[4].hist_y_hi = 0xc2f;
  meta_p1->ae_param.pixel_hist_win_cfg_se[4].hist_y_low = 0x0;
  meta_p1->ae_param.pixel_hist_win_cfg_se[4].hist_x_hi = 0x106f;
  meta_p1->ae_param.pixel_hist_win_cfg_se[4].hist_x_low = 0x0;
  meta_p1->ae_param.pixel_hist_win_cfg_se[5].hist_en = 0x1;
  meta_p1->ae_param.pixel_hist_win_cfg_se[5].hist_opt = 0x4;
  meta_p1->ae_param.pixel_hist_win_cfg_se[5].hist_bin = 0x1;
  meta_p1->ae_param.pixel_hist_win_cfg_se[5].hist_y_hi = 0x923;
  meta_p1->ae_param.pixel_hist_win_cfg_se[5].hist_y_low = 0x30b;
  meta_p1->ae_param.pixel_hist_win_cfg_se[5].hist_x_hi = 0xc53;
  meta_p1->ae_param.pixel_hist_win_cfg_se[5].hist_x_low = 0x41b;
  memset(meta_p1->ae_param.roi_hist_cfg_le, 0x0,
         sizeof(struct mtk_cam_uapi_ae_hist_cfg) * 4);
  memset(meta_p1->ae_param.roi_hist_cfg_se, 0x0,
         sizeof(struct mtk_cam_uapi_ae_hist_cfg) * 4);
  meta_p1->ae_param.aai_r1_enable = 0x0;
  memset(meta_p1->ae_param.aai_roi_map, 0x0,
         sizeof(__u8) * MTK_CAM_UAPI_ROI_MAP_BLK_NUM);
  meta_p1->ae_param.hdr_ratio = 0x3e8;
}

void getFakeAWB(struct mtk_cam_uapi_meta_raw_stats_cfg* meta_p1) {
  meta_p1->ae_awb_enable = 0x1;
  meta_p1->wb_enable = 0x1;
  meta_p1->awb_param.stat_en = 0x1;
  meta_p1->awb_param.windownum_x = 0x80;
  meta_p1->awb_param.windownum_y = 0x60;
  meta_p1->awb_param.lowthreshold_r = 0x8;
  meta_p1->awb_param.lowthreshold_g = 0x8;
  meta_p1->awb_param.lowthreshold_b = 0x8;
  meta_p1->awb_param.highthreshold_r = 0xffe;
  meta_p1->awb_param.highthreshold_g = 0xffe;
  meta_p1->awb_param.highthreshold_b = 0xffe;
  meta_p1->awb_param.lightsrc_lowthreshold_r = 0x4;
  meta_p1->awb_param.lightsrc_lowthreshold_g = 0x4;
  meta_p1->awb_param.lightsrc_lowthreshold_b = 0x4;
  meta_p1->awb_param.lightsrc_highthreshold_r = 0xfe0;
  meta_p1->awb_param.lightsrc_highthreshold_g = 0xfe0;
  meta_p1->awb_param.lightsrc_highthreshold_b = 0xffe;
  meta_p1->awb_param.pregainlimit_r = 0xffff;
  meta_p1->awb_param.pregainlimit_g = 0xffff;
  meta_p1->awb_param.pregainlimit_b = 0xffff;
  meta_p1->awb_param.pregain_r = 0x200;
  meta_p1->awb_param.pregain_g = 0x200;
  meta_p1->awb_param.pregain_b = 0x200;
  meta_p1->awb_param.valid_datawidth = 0xfff;
  meta_p1->awb_param.hdr_support_en = 0x1;
  meta_p1->awb_param.stat_mode = 0x1;
  meta_p1->awb_param.format_shift = 0x0;
  meta_p1->awb_param.error_ratio = 0x28;
  meta_p1->awb_param.postgain_r = 0x200;
  meta_p1->awb_param.postgain_g = 0x200;
  meta_p1->awb_param.postgain_b = 0x200;
  meta_p1->awb_param.postgain2_hi_r = 0x200;
  meta_p1->awb_param.postgain2_hi_g = 0x200;
  meta_p1->awb_param.postgain2_hi_b = 0x200;
  meta_p1->awb_param.postgain2_med_r = 0x200;
  meta_p1->awb_param.postgain2_med_g = 0x200;
  meta_p1->awb_param.postgain2_med_b = 0x200;
  meta_p1->awb_param.postgain2_low_r = 0x200;
  meta_p1->awb_param.postgain2_low_g = 0x200;
  meta_p1->awb_param.postgain2_low_b = 0x200;
  meta_p1->awb_param.awbxv_win_r[0] = 0x0;
  meta_p1->awb_param.awbxv_win_r[1] = 0xffffff6a;
  meta_p1->awb_param.awbxv_win_r[2] = 0xffffff6a;
  meta_p1->awb_param.awbxv_win_r[3] = 0xffffffd9;
  meta_p1->awb_param.awbxv_win_r[4] = 0xffffffd9;
  meta_p1->awb_param.awbxv_win_r[5] = 0xde;
  meta_p1->awb_param.awbxv_win_r[6] = 0x246;
  meta_p1->awb_param.awbxv_win_r[7] = 0xde;
  meta_p1->awb_param.awbxv_win_r[8] = 0x0;
  meta_p1->awb_param.awbxv_win_r[9] = 0x0;
  meta_p1->awb_param.awbxv_win_l[0] = 0x0;
  meta_p1->awb_param.awbxv_win_l[1] = 0xfffffce0;
  meta_p1->awb_param.awbxv_win_l[2] = 0xfffffce0;
  meta_p1->awb_param.awbxv_win_l[3] = 0xffffff6a;
  meta_p1->awb_param.awbxv_win_l[4] = 0xffffff6a;
  meta_p1->awb_param.awbxv_win_l[5] = 0xffffffd9;
  meta_p1->awb_param.awbxv_win_l[6] = 0xde;
  meta_p1->awb_param.awbxv_win_l[7] = 0xffffffd9;
  meta_p1->awb_param.awbxv_win_l[8] = 0x0;
  meta_p1->awb_param.awbxv_win_l[9] = 0x0;
  meta_p1->awb_param.awbxv_win_d[0] = 0x0;
  meta_p1->awb_param.awbxv_win_d[1] = 0xfffffe77;
  meta_p1->awb_param.awbxv_win_d[2] = 0xfffffdff;
  meta_p1->awb_param.awbxv_win_d[3] = 0xfffffe22;
  meta_p1->awb_param.awbxv_win_d[4] = 0xfffffdc0;
  meta_p1->awb_param.awbxv_win_d[5] = 0xfffffdf6;
  meta_p1->awb_param.awbxv_win_d[6] = 0xfffffe48;
  meta_p1->awb_param.awbxv_win_d[7] = 0xfffffdc0;
  meta_p1->awb_param.awbxv_win_d[8] = 0x0;
  meta_p1->awb_param.awbxv_win_d[9] = 0x0;
  meta_p1->awb_param.awbxv_win_u[0] = 0x0;
  meta_p1->awb_param.awbxv_win_u[1] = 0xfffffedb;
  meta_p1->awb_param.awbxv_win_u[2] = 0xfffffe77;
  meta_p1->awb_param.awbxv_win_u[3] = 0xfffffee1;
  meta_p1->awb_param.awbxv_win_u[4] = 0xfffffe22;
  meta_p1->awb_param.awbxv_win_u[5] = 0xfffffee8;
  meta_p1->awb_param.awbxv_win_u[6] = 0xfffffee8;
  meta_p1->awb_param.awbxv_win_u[7] = 0xfffffdf6;
  meta_p1->awb_param.awbxv_win_u[8] = 0x0;
  meta_p1->awb_param.awbxv_win_u[9] = 0x0;
  meta_p1->awb_param.csc_ccm[0] = 0x200;
  meta_p1->awb_param.csc_ccm[1] = 0x0;
  meta_p1->awb_param.csc_ccm[2] = 0x0;
  meta_p1->awb_param.csc_ccm[3] = 0x0;
  meta_p1->awb_param.csc_ccm[4] = 0x200;
  meta_p1->awb_param.csc_ccm[5] = 0x0;
  meta_p1->awb_param.csc_ccm[6] = 0x0;
  meta_p1->awb_param.csc_ccm[7] = 0x0;
  meta_p1->awb_param.csc_ccm[8] = 0x200;
  meta_p1->awb_param.acc = 0x9;
  meta_p1->awb_param.med_region[0] = 0xffffffd9;
  meta_p1->awb_param.med_region[1] = 0xffffff6a;
  meta_p1->awb_param.med_region[2] = 0xfffffee1;
  meta_p1->awb_param.med_region[3] = 0xfffffdc0;
  meta_p1->awb_param.low_region[0] = 0xffffff6a;
  meta_p1->awb_param.low_region[1] = 0xfffffce0;
  meta_p1->awb_param.low_region[2] = 0xfffffedb;
  meta_p1->awb_param.low_region[3] = 0xfffffdff;
  meta_p1->awb_param.pregain2_r = 0x338;
  meta_p1->awb_param.pregain2_g = 0x200;
  meta_p1->awb_param.pregain2_b = 0x419;
  meta_p1->wb_param.gain_r = 0x338;
  meta_p1->wb_param.gain_g = 0x200;
  meta_p1->wb_param.gain_b = 0x419;
  meta_p1->wb_param.clip = 0xffffff;
  meta_p1->prot.awb_param.rot_cos = 0x100;
  meta_p1->prot.awb_param.rot_sin = 0x0;
}

void getFakeAF(struct mtk_cam_uapi_meta_raw_stats_cfg* meta_p1) {
  meta_p1->af_enable = 0x0;
  memset(&(meta_p1->af_param), 0x0, sizeof(struct mtk_cam_uapi_af_param));
}

void getFakeFLK(struct mtk_cam_uapi_meta_raw_stats_cfg* meta_p1) {
  meta_p1->flk_enable = 0x1;
  meta_p1->flk_param.input_bit_sel = 0x4;
  meta_p1->flk_param.offset_y = 0x14;
  meta_p1->flk_param.crop_y = 0x19;
  meta_p1->flk_param.sgg_val[0] = 0x10;
  meta_p1->flk_param.sgg_val[1] = 0x1414;
  meta_p1->flk_param.sgg_val[2] = 0x1d1d;
  meta_p1->flk_param.sgg_val[3] = 0x2a2a;
  meta_p1->flk_param.sgg_val[4] = 0x3e3e;
  meta_p1->flk_param.sgg_val[5] = 0x5858;
  meta_p1->flk_param.sgg_val[6] = 0x7e7e;
  meta_p1->flk_param.sgg_val[7] = 0xb4b4;
  meta_p1->flk_param.noise_thr = 0xa46;
  meta_p1->flk_param.saturate_thr = 0xffff;
}

void getFakeLSC(struct mtk_cam_uapi_meta_raw_stats_cfg* meta_p1) {
  meta_p1->tsf_enable = 0x1;
  meta_p1->prot.lsc_enable = 0x1;
  meta_p1->tsf_param.horizontal_num = 0x28;
  meta_p1->tsf_param.vertical_num = 0x1e;
  meta_p1->prot.lsc_param.x_blk_num = 0x10;
  meta_p1->prot.lsc_param.y_blk_num = 0x10;
  meta_p1->prot.lsc_param.x_size = 0x800;
  meta_p1->prot.lsc_param.y_size = 0x10;
  meta_p1->prot.lsc_param.stride = 0x800;
  memcpy(meta_p1->prot.lsc_param.table, LSC_TABLE,
         sizeof(uint8_t) * MTK_CAM_LSCI_TABLE_SIZE);
  meta_p1->prot.lsc_r1.LSC_RATIO.val = 0x20;
  meta_p1->prot.slk_param.center_x = 0x834;
  meta_p1->prot.slk_param.center_y = 0x613;
  meta_p1->prot.slk_param.radius_0 = 0x307;
  meta_p1->prot.slk_param.radius_1 = 0x60e;
  meta_p1->prot.slk_param.radius_2 = 0x813;
  meta_p1->prot.slk_param.gain0 = 0x0;
  meta_p1->prot.slk_param.gain1 = 0x40;
  meta_p1->prot.slk_param.gain2 = 0x80;
  meta_p1->prot.slk_param.gain3 = 0xc0;
  meta_p1->prot.slk_param.gain4 = 0xff;
  meta_p1->prot.tsfs_r1.TSFS_DGAIN.val = 0x800;
}

void getFakeLTM_Curve_10_8(struct mtk_cam_uapi_meta_raw_stats_cfg* meta_p1) {
  memcpy(meta_p1->prot.ltm_r1.LTMTC_CURVE, LTM_CURVE_10_8,
         sizeof(uint32_t) * MTK_CAM_UAPI_LTM_CURVE_SIZE_2);
  memcpy(meta_p1->prot.ltm_r1.LTMTC_CLP, LTM_CLP_10_8,
         sizeof(uint32_t) * MTK_CAM_UAPI_LTM_CLP_SIZE_2);
}

void getFakeLTM(struct mtk_cam_uapi_meta_raw_stats_cfg* meta_p1) {
  meta_p1->prot.ltms_param.ratio_x_start = 0x0;
  meta_p1->prot.ltms_param.ratio_y_start = 0x0;
  meta_p1->prot.ltms_param.ratio_x_end = 0x3e8;
  meta_p1->prot.ltms_param.ratio_y_end = 0x3e8;
  meta_p1->prot.ltms_r1.LTMS_MAX_DIV.val = 0x8002b;
  meta_p1->prot.ltms_r1.LTMS_BLKHIST_LB.val = 0x0;
  meta_p1->prot.ltms_r1.LTMS_BLKHIST_MB.val = 0x1ffff;
  meta_p1->prot.ltms_r1.LTMS_BLKHIST_UB.val = 0x3ffff;
  meta_p1->prot.ltms_r1.LTMS_BLKHIST_INT.val = 0x10001000;
  meta_p1->prot.ltms_r1.LTMS_CLIP_TH_CAL.val = 0xff000a;
  meta_p1->prot.ltms_r1.LTMS_CLIP_TH_LB.val = 0xfff;
  meta_p1->prot.ltms_r1.LTMS_CLIP_TH_HB.val = 0xffff;
  meta_p1->prot.ltms_r1.LTMS_GLBHIST_INT.val = 0x101;
  meta_p1->prot.ltm_r1.LTM_CTRL.val = 0x10;
  meta_p1->prot.ltm_r1.LTM_BLK_NUM.val = 0x80a;
  meta_p1->prot.ltm_r1.LTM_MAX_DIV.val = 0x80037;
  meta_p1->prot.ltm_r1.LTM_CLIP.val = 0x3f;
  meta_p1->prot.ltm_r1.LTM_CFG.val = 0x1;
  meta_p1->prot.ltm_r1.LTM_CLIP_TH.val = 0x100129e;
  meta_p1->prot.ltm_r1.LTM_GAIN_MAP.val = 0x20081010;
  meta_p1->prot.ltm_r1.LTM_CVNODE_GRP0.val = 0x10000;
  meta_p1->prot.ltm_r1.LTM_CVNODE_GRP1.val = 0xd0005;
  meta_p1->prot.ltm_r1.LTM_CVNODE_GRP2.val = 0x280019;
  meta_p1->prot.ltm_r1.LTM_CVNODE_GRP3.val = 0x54003c;
  meta_p1->prot.ltm_r1.LTM_CVNODE_GRP4.val = 0x920071;
  meta_p1->prot.ltm_r1.LTM_CVNODE_GRP5.val = 0xe300b8;
  meta_p1->prot.ltm_r1.LTM_CVNODE_GRP6.val = 0x1480113;
  meta_p1->prot.ltm_r1.LTM_CVNODE_GRP7.val = 0x1c20183;
  meta_p1->prot.ltm_r1.LTM_CVNODE_GRP8.val = 0x2510207;
  meta_p1->prot.ltm_r1.LTM_CVNODE_GRP9.val = 0x2f502a0;
  meta_p1->prot.ltm_r1.LTM_CVNODE_GRP10.val = 0x3af034f;
  meta_p1->prot.ltm_r1.LTM_CVNODE_GRP11.val = 0x4800415;
  meta_p1->prot.ltm_r1.LTM_CVNODE_GRP12.val = 0x56804f1;
  meta_p1->prot.ltm_r1.LTM_CVNODE_GRP13.val = 0x66805e5;
  meta_p1->prot.ltm_r1.LTM_CVNODE_GRP14.val = 0x77f06f0;
  meta_p1->prot.ltm_r1.LTM_CVNODE_GRP15.val = 0x8ae0814;
  meta_p1->prot.ltm_r1.LTM_CVNODE_GRP16.val = 0x94f;
  meta_p1->prot.ltm_r1.LTM_OUT_STR.val = 0x10;
  meta_p1->prot.ltm_r1.LTM_ACT_WIN_X.val = 0x1fff0000;
  meta_p1->prot.ltm_r1.LTM_ACT_WIN_Y.val = 0x1fff0000;
  getFakeLTM_Curve_10_8(meta_p1);
}

void getFakeTCY(struct mtk_cam_uapi_meta_raw_stats_cfg* meta_p1) {
  meta_p1->prot.tcy_r2.TCY_TC_G1.val = 0x180010;
  meta_p1->prot.tcy_r2.TCY_TC_G2.val = 0x2a0021;
  meta_p1->prot.tcy_r2.TCY_TC_G3.val = 0x3c0033;
  meta_p1->prot.tcy_r2.TCY_TC_G4.val = 0x5e004d;
  meta_p1->prot.tcy_r2.TCY_TC_G5.val = 0x7f006e;
  meta_p1->prot.tcy_r2.TCY_TC_G6.val = 0xad0096;
  meta_p1->prot.tcy_r2.TCY_TC_G7.val = 0xdb00c4;
  meta_p1->prot.tcy_r2.TCY_TC_G8.val = 0x10700f1;
  meta_p1->prot.tcy_r2.TCY_TC_G9.val = 0x132011d;
  meta_p1->prot.tcy_r2.TCY_TC_G10.val = 0x1570145;
  meta_p1->prot.tcy_r2.TCY_TC_G11.val = 0x17c0169;
  meta_p1->prot.tcy_r2.TCY_TC_G12.val = 0x19e018d;
  meta_p1->prot.tcy_r2.TCY_TC_G13.val = 0x1c101af;
  meta_p1->prot.tcy_r2.TCY_TC_G14.val = 0x1df01d0;
  meta_p1->prot.tcy_r2.TCY_TC_G15.val = 0x1fe01ee;
  meta_p1->prot.tcy_r2.TCY_TC_G16.val = 0x22a0214;
  meta_p1->prot.tcy_r2.TCY_TC_G17.val = 0x2580241;
  meta_p1->prot.tcy_r2.TCY_TC_G18.val = 0x28a0271;
  meta_p1->prot.tcy_r2.TCY_TC_G19.val = 0x2bc02a3;
  meta_p1->prot.tcy_r2.TCY_TC_G20.val = 0x2e202cf;
  meta_p1->prot.tcy_r2.TCY_TC_G21.val = 0x30702f5;
  meta_p1->prot.tcy_r2.TCY_TC_G22.val = 0x31f0313;
  meta_p1->prot.tcy_r2.TCY_TC_G23.val = 0x337032b;
  meta_p1->prot.tcy_r2.TCY_TC_G24.val = 0x34f0343;
  meta_p1->prot.tcy_r2.TCY_TC_G25.val = 0x366035a;
  meta_p1->prot.tcy_r2.TCY_TC_G26.val = 0x37e0372;
  meta_p1->prot.tcy_r2.TCY_TC_G27.val = 0x396038a;
  meta_p1->prot.tcy_r2.TCY_TC_G28.val = 0x3ab03a0;
  meta_p1->prot.tcy_r2.TCY_TC_G29.val = 0x3c003b6;
  meta_p1->prot.tcy_r2.TCY_TC_G30.val = 0x3d303ca;
  meta_p1->prot.tcy_r2.TCY_TC_G31.val = 0x3e803dc;
  meta_p1->prot.tcy_r2.TCY_TC_G32.val = 0x40003f0;
  meta_p1->prot.tcy_r2.TCY_GAIN.val = 0x1010;
}

void getFake3AMeta(struct mtk_cam_uapi_meta_raw_stats_cfg* meta_p1) {
  // CAC Meta (No CAC)
  // meta_p1->prot.cac_param = fake_3a_meta_p1.prot.cac_param;
  // meta_p1->prot.cac_r1 = fake_3a_meta_p1.prot.cac_r1;

  getFakeAE(meta_p1);
  getFakeAWB(meta_p1);
  getFakeAF(meta_p1);
  getFakeFLK(meta_p1);
  getFakeLSC(meta_p1);
  getFakeLTM(meta_p1);
  getFakeTCY(meta_p1);
}
