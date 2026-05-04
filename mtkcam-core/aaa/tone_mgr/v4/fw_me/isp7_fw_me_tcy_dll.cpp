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
/* MediaTek Inc. (C) 2010. All rights reserved.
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
 * ACKNOWLEDGES
 * THAT IT IS RECEIVER'S SOLE RESPONSIBILITY TO OBTAIN FROM ANY THIRD PARTY ALL
 * PROPER LICENSES
 * CONTAINED IN MEDIATEK SOFTWARE. MEDIATEK SHALL ALSO NOT BE RESPONSIBLE FOR
 * ANY MEDIATEK
 * SOFTWARE RELEASES MADE TO RECEIVER'S SPECIFICATION OR TO CONFORM TO A
 * PARTICULAR
 * STANDARD OR OPEN FORUM. RECEIVER'S SOLE AND EXCLUSIVE REMEDY AND MEDIATEK'S
 * ENTIRE AND
 * CUMULATIVE LIABILITY WITH RESPECT TO THE MEDIATEK SOFTWARE RELEASED HEREUNDER
 * WILL BE,
 * AT MEDIATEK'S OPTION, TO REVISE OR REPLACE THE MEDIATEK SOFTWARE AT ISSUE,
 * OR REFUND ANY SOFTWARE LICENSE FEES OR SERVICE CHARGE PAID BY RECEIVER TO
 * MEDIATEK FOR SUCH MEDIATEK SOFTWARE AT ISSUE.
 *
 * The following software/firmware and/or related documentation ("MediaTek
 * Software")
 * have been modified by MediaTek Inc. All revisions are subject to any
 * receiver's
 * applicable license agreements with MediaTek Inc.
 */

#define LOG_TAG "FW_ME_TCY"

// isp7_fw_me_dll.cpp : Defines the exported functions for the DLL application.
#include <isp7_fw_me_tcy_dll.h>
#include <isphalimp/utils/Properties.h>
#include <stdlib.h>
#include <assert.h>
#include <string.h>
#include <stdio.h>

#ifndef MAX
#define MAX(a, b) (((a) > (b)) ? (a) : (b))
#endif
#ifndef MIN
#define MIN(a, b) (((a) < (b)) ? (a) : (b))
#endif

#define CLIP(in, lw, up) (((in) < (lw)) ? lw : (((in) > (up)) ? (up) : (in)))

CAM_ULOG_DECLARE_MODULE_ID(MOD_HALISP_QUALITY)

void constrain_by_max_delta(int* pTCY,
                            unsigned int MAX_DELTA,
                            const int* const pRefTcy) {
  int scan_start = 1;
  while (scan_start < 64) {
    bool isPositiveSet = pTCY[scan_start] > pRefTcy[scan_start] ? 1 : 0;
    int scan_end = scan_start;
    unsigned int max_delta = 0;
    while (scan_end < 64) {
      bool isPositive_this = pTCY[scan_end] > pRefTcy[scan_end] ? 1 : 0;
      if (isPositive_this == isPositiveSet) {
        unsigned int delta = abs(pTCY[scan_end] - pRefTcy[scan_end]);
        if (delta > max_delta)
          max_delta = delta;
      } else {
        break;
      }
      scan_end++;
    }
    if (MAX_DELTA < max_delta) {
      int m = 64 * MAX_DELTA / max_delta;
      for (int i = scan_start; i < scan_end; i++) {
        int refv = pRefTcy[i];
        pTCY[i] = refv + ((pTCY[i] - refv) * m + 32) / 64;
      }
    }
    scan_start = scan_end;
  }
}

int tcy_45_degree[65] = {0,   16,  32,  48,  64,  80,  96,  112, 128,  144, 160,
                         176, 192, 208, 224, 240, 256, 272, 288, 304,  320, 336,
                         352, 368, 384, 400, 416, 432, 448, 464, 480,  496, 512,
                         528, 544, 560, 576, 592, 608, 624, 640, 656,  672, 688,
                         704, 720, 736, 752, 768, 784, 800, 816, 832,  848, 864,
                         880, 896, 912, 928, 944, 960, 976, 992, 1008, 1024};

// #define TCY_MAX_FINE_TUNE_DELTA 256
#define TCY_DC_GAIN_NORM 32
#define TCY_AC_GAIN_NORM 32
void updateTCY(int* tcy_anchor,
               const int* FrmYHist,
               int sum_yhist,
               unsigned int BIN_NUM,
               unsigned int dc_gain,
               unsigned int ac_gain,
               unsigned int DELTA_UPPER_BOUND,
               unsigned int temporal_smooth_mode,
               unsigned int temporal_smooth_param1,
               const int* const prev_frame_tcy,
               bool increasingCheck) {
  tcy_anchor[0] = 0;
  tcy_anchor[64] = 1024;

  int zero_num_head = 0;
  int zero_num_tail = 0;
  int zero_bin_th = sum_yhist >> 14;
  int acc = 0;
  for (int i = 0; i < BIN_NUM; i++) {
    acc += FrmYHist[i];
    if (acc >= zero_bin_th)
      break;
    zero_num_head += (i == 0 ? 2 : 4);
  }
  acc = 0;
  for (int i = BIN_NUM - 1; i >= 0; i--) {
    acc += FrmYHist[i];
    if (acc >= zero_bin_th)
      break;
    zero_num_tail += (i == (BIN_NUM - 1) ? 2 : 4);
  }
  // CAM_ULOGD("zero_num_head=%d, zero_num_tail=%d\n", zero_num_head,
  // zero_num_tail);

  unsigned int sum = 0;
  sum = (sum_yhist * dc_gain / TCY_DC_GAIN_NORM);  // sum=21bit max.
  unsigned int base = sum / (64 - (zero_num_head + zero_num_tail));
  sum += (sum_yhist * ac_gain / TCY_AC_GAIN_NORM);  // sum=22bit max.
  if (sum == 0) {
      sum = sum_yhist;
  }

  unsigned int temp = 0;  // temp=sum=22bit max
  for (int i = 1; i < 64; i++) {
    if (i > zero_num_head && i <= (64 - zero_num_tail)) {
      temp += base;
    }
    int counter = (i < 3 || i > 62) ? 2 : 4;
    temp += (FrmYHist[(i + 1) / 4]) * ac_gain / (TCY_AC_GAIN_NORM * counter);
    tcy_anchor[i] = (1024 * temp) / sum;  // 22+10=32bit max.
  }

  // constrain by tcy 45 degree curve
  constrain_by_max_delta(tcy_anchor, DELTA_UPPER_BOUND, tcy_45_degree);

  // contrain by tcy curve of previous frame
  if (prev_frame_tcy != NULL) {
    if (temporal_smooth_mode == 0) {
      // assert(sizeofstatic_cast<int>==4);
      // int prev_tcy[65];
      // prev_tcy[0] = 0;
      // memcpy(&prev_tcy[1], prev_frame_tcy, 64*4);
      const int* prev_tcy = prev_frame_tcy - 1;
      unsigned int MAX_TEMPORAL_DELTA = temporal_smooth_param1;
      constrain_by_max_delta(tcy_anchor, MAX_TEMPORAL_DELTA, prev_tcy);
    } else if (temporal_smooth_mode == 1) {
      int weight = static_cast<int>(temporal_smooth_param1);
      for (int i = 1; i < 64; i++) {
        tcy_anchor[i] = ((1024 - weight) * tcy_anchor[i] +
                         weight * (prev_frame_tcy[i - 1]) + 512) /
                        1024;
      }
    }
  }

  if (increasingCheck) {
      for (int i = 63; i >= 0; i--) {
          if (tcy_anchor[i] >= tcy_anchor[i + 1]) {
              tcy_anchor[i] = tcy_anchor[i + 1] - 1;
          }
      }
      if (tcy_anchor[0] < 0) {
          tcy_anchor[0] = 0;
          for (int i = 1; i < 64; i++) {
              if (tcy_anchor[i] <= tcy_anchor[i - 1]) {
                  tcy_anchor[i] = tcy_anchor[i - 1] + 1;
              } else {
                  break;
              }
          }
      }
  }
}

int GetTCYStrLv2(int* tcy_cp64, int* tcy_cp64_max) {
  int bin_after_tcy[64];
  memset(bin_after_tcy, 0, sizeof(bin_after_tcy));

  int old_bin_idx = 0;
  for (int i = 0; i < 64; i++) {  // i = new bin idx
    int new_bin_y_min = 16 * i;
    int new_bin_y_max = new_bin_y_min + 16;
    while (true) {
      if (old_bin_idx >= 64)
        break;

      int old_bin_y_min = tcy_cp64[old_bin_idx];
      int old_bin_y_max = tcy_cp64[old_bin_idx + 1];
      int total_len = old_bin_y_max - old_bin_y_min;
      int delta_max = tcy_cp64_max[old_bin_idx + 1] - tcy_cp64_max[old_bin_idx];
      if (old_bin_y_min >= new_bin_y_min && old_bin_y_max <= new_bin_y_max) {
        bin_after_tcy[i] += delta_max;
        old_bin_idx++;
        continue;
      } else if (old_bin_y_min >= new_bin_y_max) {
        break;
      } else {
        if (old_bin_y_max <= new_bin_y_max) {
          int this_len = old_bin_y_max - MAX(new_bin_y_min, old_bin_y_min);
          bin_after_tcy[i] +=
              ((delta_max * this_len + (total_len / 2)) / total_len);
          old_bin_idx++;
          continue;
        } else {
          int this_len = new_bin_y_max - MAX(new_bin_y_min, old_bin_y_min);
          bin_after_tcy[i] +=
              ((delta_max * this_len + (total_len / 2)) / total_len);
          break;
        }
      }
    }
  }

#if 0
    int temp = 0;
    for (int i = 0; i < 64; i++) {
        temp += (bin_after_tcy[i] * bin_after_tcy[i]);
    }
    return (temp + 2048) / 4096;
#else
  int temp = bin_after_tcy[0] + bin_after_tcy[1];
  int tcy_sum = 0;
  tcy_sum += temp * temp;
  for (int i = 0; i < 15; i++) {
    temp = bin_after_tcy[i * 4 + 2] + bin_after_tcy[i * 4 + 3] +
           bin_after_tcy[i * 4 + 4] + bin_after_tcy[i * 4 + 5];
    tcy_sum += temp * temp;
  }
  temp = bin_after_tcy[62] + bin_after_tcy[63];
  tcy_sum += temp * temp;
  return MIN(((tcy_sum + 2048) / 4096), 255);
#endif
}

void fw_me_tcy_default_curve(FW_ME_TCY_FST_T* pOutput_TCY_FST,
    TO_ME_TCY_TCY_CURVE_CP_T* p_prev_TCY_CP) {
    if (pOutput_TCY_FST == NULL)
        return;

    for (int i = 0; i < 32; i++) {
        REG_FWME_TCY_TC_G1 gn;
        gn.val = 0;
        gn.bits.TCY_TC_P1 = (2 * i + 1) << 4;
        gn.bits.TCY_TC_P2 = (2 * i + 2) << 4;
        pOutput_TCY_FST->output_tcy_curve.val[i] = gn.val;
        if (p_prev_TCY_CP) {
            p_prev_TCY_CP->val[i] = gn.val;
        }
    }
    pOutput_TCY_FST->output_tcy_curve.curve.TCY_GAIN.bits.TCY_U_GAIN = 16;
    pOutput_TCY_FST->output_tcy_curve.curve.TCY_GAIN.bits.TCY_V_GAIN = 16;

    pOutput_TCY_FST->output_tcy_slope.slope.TCY_SLOPE_0.SLOPE_0 = 32;
    pOutput_TCY_FST->output_tcy_slope.slope.TCY_SLOPE_0.SLOPE_1 = 32;
    pOutput_TCY_FST->output_tcy_slope.slope.TCY_SLOPE_0.SLOPE_2 = 32;
    pOutput_TCY_FST->output_tcy_slope.slope.TCY_SLOPE_0.SLOPE_3 = 32;
    pOutput_TCY_FST->output_tcy_slope.slope.TCY_SLOPE_4.SLOPE_4 = 32;
    pOutput_TCY_FST->output_tcy_slope.slope.TCY_SLOPE_4.SLOPE_5 = 32;
    pOutput_TCY_FST->output_tcy_slope.slope.TCY_SLOPE_4.SLOPE_6 = 32;
    pOutput_TCY_FST->output_tcy_slope.slope.TCY_SLOPE_4.SLOPE_7 = 32;
    pOutput_TCY_FST->output_tcy_slope.slope.TCY_SLOPE_8.SLOPE_8 = 32;
    pOutput_TCY_FST->output_tcy_slope.slope.TCY_SLOPE_8.SLOPE_9 = 32;
    pOutput_TCY_FST->output_tcy_slope.slope.TCY_SLOPE_8.SLOPE_A = 32;
    pOutput_TCY_FST->output_tcy_slope.slope.TCY_SLOPE_8.SLOPE_B = 32;
    pOutput_TCY_FST->output_tcy_slope.slope.TCY_SLOPE_C.SLOPE_C = 32;
    pOutput_TCY_FST->output_tcy_slope.slope.TCY_SLOPE_C.SLOPE_D = 32;
    pOutput_TCY_FST->output_tcy_slope.slope.TCY_SLOPE_C.SLOPE_E = 32;
    pOutput_TCY_FST->output_tcy_slope.slope.TCY_SLOPE_C.SLOPE_F = 32;

    pOutput_TCY_FST->output_tcy_str.strength.TCY_STR_LV_0 = 32;
    pOutput_TCY_FST->output_tcy_str.strength.TCY_STR_LV_1 = 32;
}

#define BIN_NUM 17
void fw_me_tcy_fit_curve(const isp_fwmetcy_Param* const pNVRAM,
                    const int* const tncsyo,
                    void* pWorking_Buffer,
    FW_ME_TCY_FST_T* pOutput_TCY_FST) {

    TO_ME_TCY_TCY_CURVE_CP_T* p_prev_TCY_CP =
        reinterpret_cast<TO_ME_TCY_TCY_CURVE_CP_T*>(pWorking_Buffer);
    // handle null input cases
    if (tncsyo == NULL) {
        fw_me_tcy_default_curve(pOutput_TCY_FST, p_prev_TCY_CP);
        return;
    }
    // memset(pOutput_TCY_FST, 0, sizeof(FW_ME_TCY_FST_T));
    int YFrmHist[BIN_NUM];
    memcpy(YFrmHist, tncsyo, sizeof(YFrmHist));
    int tcy_cp64[65];

    // Step1: normalize sum(YFrmHist) to 18 bits max
    int sum_org = 0;  // 18 bit max
    for (int i = 0; i < BIN_NUM; i++) {
      sum_org += YFrmHist[i];
    }
    int shift_bit = 0;
    while (sum_org >= 262144) {
      sum_org >>= 1;
      shift_bit++;
    }

    sum_org = 0;
    int rounding = shift_bit == 0 ? 0 : (1 << (shift_bit - 1));
    for (int i = 0; i < BIN_NUM; i++) {
      YFrmHist[i] = ((YFrmHist[i] + rounding) >> shift_bit);
      sum_org += YFrmHist[i];
    }

    if (sum_org == 0) {
        fw_me_tcy_default_curve(pOutput_TCY_FST, p_prev_TCY_CP);
        return;
    }

    // Step2: produce ideal TCY curve and tcy_strength_lv0
    int tcy_cp64_max[65];
    updateTCY(tcy_cp64_max, YFrmHist, sum_org, BIN_NUM, 0, TCY_AC_GAIN_NORM,
              1024, 0, 1024, NULL, false);
    int tcy_strength_lv0 = GetTCYStrLv2(tcy_45_degree, tcy_cp64_max);

    // Step3: produce output tcy curve and tcy_strength_lv1
    int prev_tcy_curve[64];
    for (int i = 0; i < 32; i++) {
        REG_FWME_TCY_TC_G1 gn;
        gn.val = p_prev_TCY_CP->val[i];
        prev_tcy_curve[2 * i + 0] = gn.bits.TCY_TC_P1;
        prev_tcy_curve[2 * i + 1] = gn.bits.TCY_TC_P2;
    }
    if (pNVRAM->FW_ME_TCY_MODE_SEL == 1) {
      // int tcu_45_degree[65] = { 0, 16, 32, 48, 64, 80, 96, 112, 128, 144,
      // 160, 176, 192, 208, 224, 240, 256, 272, 288, 304, 320, 336, 352, 368,
      // 384, 400, 416, 432, 448, 464, 480, 496, 512, 528, 544, 560, 576, 592,
      // 608, 624, 640, 656, 672, 688, 704, 720, 736, 752, 768, 784, 800, 816,
      // 832, 848, 864, 880, 896, 912, 928, 944, 960, 976, 992, 1008, 1024 };
      // memcpy(tcy_cp64, tcu_45_degree, sizeof(tcu_45_degree));
      int fixed_tcy[65] = {
          0,   63,  168, 245, 303, 343, 362, 377, 390, 402, 416, 426,  437,
          447, 457, 467, 478, 489, 499, 510, 519, 530, 540, 550, 561,  570,
          580, 589, 598, 609, 620, 628, 636, 645, 656, 668, 678, 690,  700,
          711, 723, 734, 744, 756, 769, 782, 797, 810, 821, 835, 850,  861,
          872, 885, 898, 911, 923, 938, 951, 962, 974, 987, 999, 1013, 1024};
      memcpy(tcy_cp64, fixed_tcy, sizeof(fixed_tcy));
    } else if (pNVRAM->FW_ME_TCY_MODE_SEL == 2) {
      // int dc_gain = CLIP((tcy_strength_lv0 / 3), 16, 40);
      // int dc_gain = CLIP((tcy_strength_lv0 / 2), 8, 64); better
      int str_v = (tcy_strength_lv0 - 30);
      unsigned int dc_gain = static_cast<unsigned int>CLIP(str_v, 0, 32);
      updateTCY(tcy_cp64, YFrmHist, sum_org, BIN_NUM, dc_gain,
                pNVRAM->FW_ME_TCY_AC_GAIN,
                pNVRAM->FW_ME_TCY_MAX_FINE_TUNE_DELTA,
                pNVRAM->FW_ME_TCY_TEMPORAL_SMOOTH_MODE,
                pNVRAM->FW_ME_TCY_TEMPORAL_SMOOTH_PARAM1,
                prev_tcy_curve, true);
    } else {
      updateTCY(tcy_cp64, YFrmHist, sum_org, BIN_NUM,
                pNVRAM->FW_ME_TCY_DC_GAIN,
                pNVRAM->FW_ME_TCY_AC_GAIN,
                pNVRAM->FW_ME_TCY_MAX_FINE_TUNE_DELTA,
                pNVRAM->FW_ME_TCY_TEMPORAL_SMOOTH_MODE,
                pNVRAM->FW_ME_TCY_TEMPORAL_SMOOTH_PARAM1,
                prev_tcy_curve, true);
    }

    int tcy_strength_lv1 = GetTCYStrLv2(tcy_cp64, tcy_cp64_max);

    // Step4: produce slope of output tcy curve
    int cp = 1;
    int TCY_SLOPE[16];
    for (int i = 0; i < 16; i++) {
      // x -> TCY curve -> y ; x and y are 8bit
      int y = 32 + 64 * i;
      for (; cp <= 64; cp++) {
        if (tcy_cp64[cp] >= y) {
          int dy = tcy_cp64[cp] - y;
          int Y = tcy_cp64[cp] - tcy_cp64[cp - 1];  // Y != 0, no horizontal
                                                    // segment should be
                                                    // guaranteed
          if (Y <= 0) {
              Y = 1;
              CAM_ULOGMD("ERROR! Y<=0\n");
          }
          int dx = (16 * dy + Y / 2) / Y;
          int x = 16 * cp - dx;
          int xl = CLIP(x - 32, 0, 960);
          int xr = xl + 64;
          int yb = CLIP(((16 - (xl % 16)) * tcy_cp64[xl / 16] +
                         (xl % 16) * tcy_cp64[1 + (xl / 16)] + 8) /
                            16,
                        0, 1024);
          int yt;
          if (xr >= 1024) {
              yt = 1024;
          } else {
              yt = CLIP(((16 - (xr % 16)) * tcy_cp64[xr / 16] +
                     (xr % 16) * tcy_cp64[1 + (xr / 16)] + 8) / 16, 0, 1024);
          }
          int slope = CLIP((yt - yb + 1) / 2, 0, 255);
          TCY_SLOPE[i] = slope;
          TCY_SLOPE[i] = slope;
          break;
        }
      }
    }

    // assign output values
    for (int i = 0; i < 32; i++) {
      REG_FWME_TCY_TC_G1 gn;
      gn.val = 0;
      gn.bits.TCY_TC_P1 = tcy_cp64[2*i + 1];
      gn.bits.TCY_TC_P2 = tcy_cp64[2*i + 2];
      pOutput_TCY_FST->output_tcy_curve.val[i] = gn.val;
      p_prev_TCY_CP->val[i] = gn.val;
    }
    pOutput_TCY_FST->output_tcy_curve.curve.TCY_GAIN.bits.TCY_U_GAIN = 16;
    pOutput_TCY_FST->output_tcy_curve.curve.TCY_GAIN.bits.TCY_V_GAIN = 16;

    pOutput_TCY_FST->output_tcy_slope.slope.TCY_SLOPE_0.SLOPE_0 = TCY_SLOPE[0];
    pOutput_TCY_FST->output_tcy_slope.slope.TCY_SLOPE_0.SLOPE_1 = TCY_SLOPE[1];
    pOutput_TCY_FST->output_tcy_slope.slope.TCY_SLOPE_0.SLOPE_2 = TCY_SLOPE[2];
    pOutput_TCY_FST->output_tcy_slope.slope.TCY_SLOPE_0.SLOPE_3 = TCY_SLOPE[3];
    pOutput_TCY_FST->output_tcy_slope.slope.TCY_SLOPE_4.SLOPE_4 = TCY_SLOPE[4];
    pOutput_TCY_FST->output_tcy_slope.slope.TCY_SLOPE_4.SLOPE_5 = TCY_SLOPE[5];
    pOutput_TCY_FST->output_tcy_slope.slope.TCY_SLOPE_4.SLOPE_6 = TCY_SLOPE[6];
    pOutput_TCY_FST->output_tcy_slope.slope.TCY_SLOPE_4.SLOPE_7 = TCY_SLOPE[7];
    pOutput_TCY_FST->output_tcy_slope.slope.TCY_SLOPE_8.SLOPE_8 = TCY_SLOPE[8];
    pOutput_TCY_FST->output_tcy_slope.slope.TCY_SLOPE_8.SLOPE_9 = TCY_SLOPE[9];
    pOutput_TCY_FST->output_tcy_slope.slope.TCY_SLOPE_8.SLOPE_A = TCY_SLOPE[10];
    pOutput_TCY_FST->output_tcy_slope.slope.TCY_SLOPE_8.SLOPE_B = TCY_SLOPE[11];
    pOutput_TCY_FST->output_tcy_slope.slope.TCY_SLOPE_C.SLOPE_C = TCY_SLOPE[12];
    pOutput_TCY_FST->output_tcy_slope.slope.TCY_SLOPE_C.SLOPE_D = TCY_SLOPE[13];
    pOutput_TCY_FST->output_tcy_slope.slope.TCY_SLOPE_C.SLOPE_E = TCY_SLOPE[14];
    pOutput_TCY_FST->output_tcy_slope.slope.TCY_SLOPE_C.SLOPE_F = TCY_SLOPE[15];

    pOutput_TCY_FST->output_tcy_str.strength.TCY_STR_LV_0 = tcy_strength_lv0;
    pOutput_TCY_FST->output_tcy_str.strength.TCY_STR_LV_1 = tcy_strength_lv1;
}

bool fw_me_tcy_adb(const int* const tncsyo,
    void* pWorking_Buffer,
    FW_ME_TCY_FST_T* pOutput_TCY_FST) {

    int dbg_en = 0; /* For Alg. OA simulation */

    // Enable FW_ME_TCY adb command.
    dbg_en = mtk::isphal::GET_PROP("vendor.debug.fwmetcy.dbg_en", 0);

    if (dbg_en) {
        TO_ME_TCY_TCY_CURVE_CP_T* p_prev_TCY_CP =
            reinterpret_cast<TO_ME_TCY_TCY_CURVE_CP_T*>(pWorking_Buffer);

        fw_me_tcy_default_curve(pOutput_TCY_FST, NULL);
        REG_FWME_TCY_TC_G1 gn;
        gn.val = 0;
        gn.bits.TCY_TC_P1 = 70;
        gn.bits.TCY_TC_P2 = 74;
        pOutput_TCY_FST->output_tcy_curve.val[1] = gn.val;
        p_prev_TCY_CP->val[1] = gn.val;

        int tag_value;
        if (tncsyo == NULL) {
            tag_value = 16;
        } else {
            REG_FWME_TCY_TC_G1 temp;
            temp.val = p_prev_TCY_CP->val[0];
            tag_value = (temp.bits.TCY_TC_P1 + 1) % 64;
        }
        gn.bits.TCY_TC_P1 = tag_value;
        gn.bits.TCY_TC_P2 = 64;
        pOutput_TCY_FST->output_tcy_curve.val[0] = gn.val;
        p_prev_TCY_CP->val[0] = gn.val;
        pOutput_TCY_FST->output_tcy_slope.slope.TCY_SLOPE_0.SLOPE_0 = tag_value;
        pOutput_TCY_FST->output_tcy_str.strength.TCY_STR_LV_0 = tag_value;
        return true;
    }
    return false;
}

void fw_me_tcy_core(const isp_fwmetcy_Param* const pNVRAM,
                    const int* const tncsyo,
                    void* pWorking_Buffer,
                    FW_ME_TCY_FST_T* pOutput_TCY_FST,
                    isp_fwmetcy_Param* pEXIF) {
  if (pNVRAM == NULL) {
      CAM_ULOGMD("ERROR! isp_fwmetcy_Param* pNVRAM is null\n");
      return;
  }
  if (pWorking_Buffer == NULL) {
      CAM_ULOGMD("ERROR! pWorking_Buffer is null\n");
      return;
  }
  if (pOutput_TCY_FST == NULL) {
      CAM_ULOGMD("ERROR! FW_ME_TCY_FST_T* pOutput_TCY_FSTis null\n");
      return;
  }

  // set EXIF data
  if (pEXIF != NULL)
      memcpy(pEXIF, pNVRAM, sizeof(isp_fwmetcy_Param));

  // run adb command and return
  if (fw_me_tcy_adb(tncsyo, pWorking_Buffer, pOutput_TCY_FST)) {
      return;
  }

  fw_me_tcy_fit_curve(pNVRAM, tncsyo, pWorking_Buffer, pOutput_TCY_FST);
}
