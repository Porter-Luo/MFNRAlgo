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
#define LOG_TAG "tnrfwmfnr"

#ifndef ENABLE_MY_LOG
#define ENABLE_MY_LOG (1)
#endif

#include <math.h>

#include <fw_tnr/isp_tnrfw.h>

#include <Log_util.h>
#include <isphalimp/utils/Log.h>  // MTKISPHAL_LOG

#define MIN(sa, sb) (((sa) < (sb)) ? (sa) : (sb))
#define MAX(sa, sb) (((sa) > (sb)) ? (sa) : (sb))
#define CLIP(a, al, ah) MIN(MAX(a, al), ah)

#include <aaahal/source/Hal3A/utils/property_utils.h>
#include <isphalimp/utils/Properties.h>  // mtk::isphal::GET_PROP

static int paraPropertyGet(const char* key, int defValue) {
  int temp = defValue;
  getPropInt(key, &temp, defValue);
  return temp;
}

namespace NSIspTuning {

static int TNR_gfExpMax[256] = {0};
static int TNR_gfExpMin[256] = {0};

void TNR_SW2HW_MFNR(isp_swtnr_Param& rTNR_SW,                 // SW reg settings
                    mtk_img_uapi_regmap_raw_tnr& rTNR_HW,     // HW reg settings
                    mtk_img_uapi_tnr_param_prot& rTNR_PARAM,  // tnr param
                    int scale_total,
                    int scale_index,
                    int frame_total,
                    int frame_index,
                    int fall_back_rate,  // From ME FW
                    const int* curveTCY) {
  int scale_index_original = scale_index;
  frame_index = CLIP(frame_index, 0, 255);

  // Scale index and frame index
  rTNR_HW.TNR_TOP_CTRL2.bits.TNR_SCALE_IDX = scale_index;
  rTNR_HW.TNR_TOP_CTRL2.bits.TNR_FRAME_IDX = frame_index;

  // Fall back mode
  /*int TNR_FB_ROLL = rTNR_SW.TNR_FB_ROLL;
  int TNR_FB_LE = rTNR_SW.TNR_FB_LE;
  int TNR_FB_XD = rTNR_SW.TNR_FB_XD;
  int TNR_FB_LC = rTNR_SW.TNR_FB_LC;
  int TNR_FB_BD = rTNR_SW.TNR_FB_BD;
  int TNR_FB_DMA = rTNR_SW.TNR_FB_DMA;
  int TNR_FB_STNLM = rTNR_SW.TNR_FB_STNLM;
  int TNR_FB_RATE = fall_back_rate;*/

  int TNR_FB_ROLL = 0;
  int TNR_FB_LE = 0;
  int TNR_FB_XD = 0;
  int TNR_FB_LC = 0;
  int TNR_FB_BD = 0;
  int TNR_FB_DMA = 0;
  int TNR_FB_STNLM = 0;
  int TNR_FB_RATE = fall_back_rate;

  HAL_LLD2_IF(true, "scale_index = %d frame_index = %d", scale_index,
              frame_index);
  // SLK-related registers
  // rTNR_HW.TNR_SLK_ITUNE_CTRL.bits.TNR_SLK_ITUNE_AUTO_CONFIG = 1;

  // For difference mode
  rTNR_HW.TNR_DIFF_MAP_GEN.bits.TNR_DMG_EXPOSURE_EN = 0;

  // General
  // MCNR Application
  // int FUS_MODE = (scale_index_original == (scale_total - 1)) ? 6 : 5;
  int FUS_MODE = 0;
  if (scale_index == 6)  // DS4
    FUS_MODE = 6;
  rTNR_HW.TNR_TOP_CTRL.bits.TNR_FUS_MODE = FUS_MODE;
  // int FUS_SS_EN = rTNR_SW.TNR_FUS_SS_EN;
  int FUS_SS_EN = 0;  // MFNR
  if (FUS_SS_EN == 0)
    rTNR_HW.TNR_TOP_CTRL.bits.TNR_FUS_SS_EN = 0;
  else
    rTNR_HW.TNR_TOP_CTRL.bits.TNR_FUS_SS_EN =
        (scale_index_original == (scale_total - 2)) ? 1 : 0;

  // Find the maximum MS_ALPHA_PRECISION such that
  // MS_ALPHA_PRECISION x N < 256
  int MS_ALPHA_PRECISION = 0;
  if (0 < frame_total && 8 > frame_total)
    MS_ALPHA_PRECISION = 32;
  else if (frame_total == 8)
    MS_ALPHA_PRECISION = 31;
  else if (frame_total == 9)
    MS_ALPHA_PRECISION = 28;
  else if (frame_total == 10)
    MS_ALPHA_PRECISION = 25;
  else
    MS_ALPHA_PRECISION = 32;

  rTNR_HW.TNR_MULTISCALE_ROLLING.bits.TNR_MS_ALPHA_PRECISION =
      MS_ALPHA_PRECISION;
  rTNR_HW.TNR_BLENDING_PRIOR_0.bits.TNR_ALPHA_PRECISION_SQUARE =
      MS_ALPHA_PRECISION * MS_ALPHA_PRECISION;
  rTNR_HW.TNR_PADDING_1.bits.TNR_VB_SEL_EN = 0;

  // rTNR_PARAM.tnr_vb_sel_en = 0;
  rTNR_PARAM.tnr_frame_idx = frame_index;
  rTNR_PARAM.tnr_frame_total = frame_total;

  // AI motion map
  rTNR_HW.TNR_AI_MP.bits.TNR_AIMP_MODE = rTNR_SW.TNR_AIMP_MODE;
  rTNR_HW.TNR_GUIDE_AI.bits.TNR_GUIDE_DE_T_WT = rTNR_SW.TNR_GUIDE_DE_T_WT;
  rTNR_HW.TNR_GUIDE_AI.bits.TNR_GUIDE_DE_G_WT = rTNR_SW.TNR_GUIDE_DE_G_WT;
  rTNR_HW.TNR_GUIDE_AI.bits.TNR_GUIDE_AM_FUSE = rTNR_SW.TNR_GUIDE_AM_FUSE;
  // MFNR application
  // rTNR_HW.TNR_SWAP_EN.bits.TNR_SWAP_EN = rTNR_SW.TNR_SWAP_EN;
  rTNR_HW.TNR_SWAP_EN.bits.TNR_SWAP_EN = 1;

  // Fixed HW registers - part 1 (setting)
  rTNR_HW.TNR_TOP_CTRL.bits.TNR_OUT_RND_EN = 1;
  rTNR_HW.TNR_TOP_CTRL.bits.TNR_TNRS_EN = 1;
  rTNR_HW.TNR_TOP_CTRL.bits.TNR_STAT_CLR = 0;
  rTNR_HW.TNR_TOP_CTRL.bits.TNR_HIST_CLR = 1;
  // Fixed HW registers - part 2 (disable)
  // rTNR_HW.TNR_FREQ_NR_0.bits.TNR_FREQ_NLM_EN = 0;
  // rTNR_HW.TNR_MOTION_DETECTION_0.bits.TNR_DE_DIF_RATIO = 0;
  // rTNR_HW.TNR_MOTION_DETECTION_0.bits.TNR_DE_VAR_RATIO = 0;
  // rTNR_HW.TNR_MOTION_DETECTION_0.bits.TNR_DE_TXT_RATIO = 0;
  // Fixed HW registers - part 3 (3DNR3.5 new)
  // rTNR_HW.TNR_NLM_THR_1.bits.TNR_BLKVAR_TOLERANCE = 18;
  // rTNR_HW.TNR_NLM_THR_1.bits.TNR_CENTVAR_TOLERANCE = 26;
  // rTNR_HW.TNR_NLM_THR_1.bits.TNR_TOLERANCE_CLIP = 4;
  // rTNR_HW.TNR_NLM_THR_2.bits.TNR_SAD_INVWEI = 16;
  // rTNR_HW.TNR_NLM_THR_2.bits.TNR_CENT_CAND_WEI = 32;
  // Fixed HW registers - part 4 (3DNR3.5 old)
  // Fixed HW registers - part 5 (ink mode)
  rTNR_HW.TNR_YCNR_DBG_6.bits.TNR_ink_en = 0;
  rTNR_HW.TNR_YCNR_DBG_6.bits.TNR_ink_y_en = 0;
  rTNR_HW.TNR_YCNR_DBG_6.bits.TNR_ink_sel = 0;
  rTNR_HW.TNR_YCNR_DBG_6.bits.TNR_ink_level_disp = 0;
  rTNR_HW.TNR_YCNR_DBG_9.bits.TNR_ink_color_y0 = 0;
  rTNR_HW.TNR_YCNR_DBG_9.bits.TNR_ink_color_y1 = 1;
  rTNR_HW.TNR_YCNR_DBG_9.bits.TNR_ink_color_y2 = 2;
  rTNR_HW.TNR_YCNR_DBG_9.bits.TNR_ink_color_y3 = 3;
  rTNR_HW.TNR_YCNR_DBG_9.bits.TNR_ink_color_y4 = 4;
  rTNR_HW.TNR_YCNR_DBG_9.bits.TNR_ink_color_y5 = 5;
  rTNR_HW.TNR_YCNR_DBG_9.bits.TNR_ink_color_y6 = 6;
  rTNR_HW.TNR_YCNR_DBG_9.bits.TNR_ink_color_y7 = 7;
  rTNR_HW.TNR_YCNR_DBG_10.bits.TNR_ink_color_y8 = 8;
  rTNR_HW.TNR_YCNR_DBG_10.bits.TNR_ink_color_y9 = 9;
  rTNR_HW.TNR_YCNR_DBG_10.bits.TNR_ink_color_y10 = 10;
  rTNR_HW.TNR_YCNR_DBG_10.bits.TNR_ink_color_y11 = 11;
  rTNR_HW.TNR_YCNR_DBG_10.bits.TNR_ink_color_y12 = 12;
  rTNR_HW.TNR_YCNR_DBG_10.bits.TNR_ink_color_y13 = 13;
  rTNR_HW.TNR_YCNR_DBG_10.bits.TNR_ink_color_y14 = 14;
  rTNR_HW.TNR_YCNR_DBG_10.bits.TNR_ink_color_y15 = 15;
  rTNR_HW.TNR_YCNR_DBG_11.bits.TNR_ink_color_c0 = 0;
  rTNR_HW.TNR_YCNR_DBG_11.bits.TNR_ink_color_c1 = 1;
  rTNR_HW.TNR_YCNR_DBG_11.bits.TNR_ink_color_c2 = 2;
  rTNR_HW.TNR_YCNR_DBG_11.bits.TNR_ink_color_c3 = 3;
  rTNR_HW.TNR_YCNR_DBG_11.bits.TNR_ink_color_c4 = 4;
  rTNR_HW.TNR_YCNR_DBG_11.bits.TNR_ink_color_c5 = 5;
  rTNR_HW.TNR_YCNR_DBG_11.bits.TNR_ink_color_c6 = 6;
  rTNR_HW.TNR_YCNR_DBG_11.bits.TNR_ink_color_c7 = 7;
  rTNR_HW.TNR_YCNR_DBG_12.bits.TNR_ink_color_c8 = 8;
  rTNR_HW.TNR_YCNR_DBG_12.bits.TNR_ink_color_c9 = 9;
  rTNR_HW.TNR_YCNR_DBG_12.bits.TNR_ink_color_c10 = 10;
  rTNR_HW.TNR_YCNR_DBG_12.bits.TNR_ink_color_c11 = 11;
  rTNR_HW.TNR_YCNR_DBG_12.bits.TNR_ink_color_c12 = 12;
  rTNR_HW.TNR_YCNR_DBG_12.bits.TNR_ink_color_c13 = 13;
  rTNR_HW.TNR_YCNR_DBG_12.bits.TNR_ink_color_c14 = 14;
  rTNR_HW.TNR_YCNR_DBG_12.bits.TNR_ink_color_c15 = 15;
  rTNR_HW.TNR_YCNR_DBG_13.bits.TNR_ink_ratio = 4;
  rTNR_HW.TNR_ME_INK.bits.TNR_ME_INK_EN = 0;

  // ---------------------- Compensation stage ----------------------
  // Exposure compensation
  // rTNR_HW.TNR_EXPOSURE.bits.TNR_EC_EN = 0;  // rTNR_SW.TNR_EC_EN;
  // rTNR_HW.TNR_EXPOSURE.bits.TNR_EC_GAIN = 64;  // rTNR_SW.TNR_EC_GAIN;

  // Brightness compensation
  int BC_EN = rTNR_SW.TNR_BC_EN;
  rTNR_HW.TNR_TEMPORAL.bits.TNR_BC_Y_EN = BC_EN;
  rTNR_HW.TNR_TEMPORAL.bits.TNR_BC_UV_EN = BC_EN;
  int BC_RANGE_DFT_Y = rTNR_SW.TNR_BC_RANGE_DFT_Y;
  float BC_RATE_INV_Y = rTNR_SW.TNR_BC_RATE_INV_Y / 16.0;
  int BC_RANGE_DFT_UV = rTNR_SW.TNR_BC_RANGE_DFT_UV;
  float BC_RATE_INV_UV = rTNR_SW.TNR_BC_RATE_INV_UV / 16.0;

  rTNR_HW.TNR_COMPENSATION.bits.TNR_BC_RANGE_Y = static_cast<unsigned int>(
      static_cast<float>(BC_RANGE_DFT_Y) /
          pow(BC_RATE_INV_Y, static_cast<float>(scale_index)) +
      0.5);

  rTNR_HW.TNR_COMPENSATION.bits.TNR_BC_RANGE_UV = static_cast<int>(
      static_cast<float>(BC_RANGE_DFT_UV) /
          pow(BC_RATE_INV_UV, static_cast<float>(scale_index)) +
      0.5);

  // Luminance enhancement
  rTNR_HW.TNR_LUMA_ENHANCEMENT.bits.TNR_LE_EN = rTNR_SW.TNR_LE_EN;
  float LE_GAMMA;
  if (scale_index == 0)
    LE_GAMMA = static_cast<float>(rTNR_SW.TNR_LE_GAMMA0) / 1024.0;
  else if (scale_index == 1)
    LE_GAMMA = static_cast<float>(rTNR_SW.TNR_LE_GAMMA1) / 1024.0;
  else if (scale_index == 2)
    LE_GAMMA = static_cast<float>(rTNR_SW.TNR_LE_GAMMA2) / 1024.0;
  else if (scale_index == 3)
    LE_GAMMA = static_cast<float>(rTNR_SW.TNR_LE_GAMMA3) / 1024.0;
  else if (scale_index == 4)
    LE_GAMMA = static_cast<float>(rTNR_SW.TNR_LE_GAMMA4) / 1024.0;
  else
    LE_GAMMA = static_cast<float>(rTNR_SW.TNR_LE_GAMMA5) / 1024.0;

  int curve255[256] = {0}, i;
  for (i = 0; i < 256; i++)
    curve255[i] = static_cast<int>(
        255 * pow(static_cast<float>(i) / 255.0, LE_GAMMA) + 0.5);
  int curveGAMMA[64] = {0};
  curveGAMMA[0] = curve255[0];
  curveGAMMA[1] = curve255[4];
  curveGAMMA[2] = curve255[8];
  curveGAMMA[3] = curve255[12];
  curveGAMMA[4] = curve255[16];
  curveGAMMA[5] = curve255[20];
  curveGAMMA[6] = curve255[24];
  curveGAMMA[7] = curve255[28];
  curveGAMMA[8] = curve255[32];
  curveGAMMA[9] = curve255[36];
  curveGAMMA[10] = curve255[40];
  curveGAMMA[11] = curve255[44];
  curveGAMMA[12] = curve255[48];
  curveGAMMA[13] = curve255[52];
  curveGAMMA[14] = curve255[56];
  curveGAMMA[15] = curve255[60];
  curveGAMMA[16] = curve255[64];
  curveGAMMA[17] = curve255[68];
  curveGAMMA[18] = curve255[72];
  curveGAMMA[19] = curve255[76];
  curveGAMMA[20] = curve255[80];
  curveGAMMA[21] = curve255[84];
  curveGAMMA[22] = curve255[88];
  curveGAMMA[23] = curve255[92];
  curveGAMMA[24] = curve255[96];
  curveGAMMA[25] = curve255[100];
  curveGAMMA[26] = curve255[104];
  curveGAMMA[27] = curve255[108];
  curveGAMMA[28] = curve255[112];
  curveGAMMA[29] = curve255[116];
  curveGAMMA[30] = curve255[120];
  curveGAMMA[31] = curve255[124];
  curveGAMMA[32] = curve255[128];
  curveGAMMA[33] = curve255[132];
  curveGAMMA[34] = curve255[136];
  curveGAMMA[35] = curve255[140];
  curveGAMMA[36] = curve255[144];
  curveGAMMA[37] = curve255[148];
  curveGAMMA[38] = curve255[152];
  curveGAMMA[39] = curve255[156];
  curveGAMMA[40] = curve255[160];
  curveGAMMA[41] = curve255[164];
  curveGAMMA[42] = curve255[168];
  curveGAMMA[43] = curve255[172];
  curveGAMMA[44] = curve255[176];
  curveGAMMA[45] = curve255[180];
  curveGAMMA[46] = curve255[184];
  curveGAMMA[47] = curve255[188];
  curveGAMMA[48] = curve255[192];
  curveGAMMA[49] = curve255[196];
  curveGAMMA[50] = curve255[200];
  curveGAMMA[51] = curve255[204];
  curveGAMMA[52] = curve255[208];
  curveGAMMA[53] = curve255[212];
  curveGAMMA[54] = curve255[216];
  curveGAMMA[55] = curve255[220];
  curveGAMMA[56] = curve255[224];
  curveGAMMA[57] = curve255[228];
  curveGAMMA[58] = curve255[232];
  curveGAMMA[59] = curve255[236];
  curveGAMMA[60] = curve255[240];
  curveGAMMA[61] = curve255[244];
  curveGAMMA[62] = curve255[248];
  curveGAMMA[63] = curve255[252];
  int curveBLD[64] = {0};
  float curveRatio = static_cast<float>(rTNR_SW.TNR_LE_GAMMA_RATIO) / 255.0;
  for (i = 0; i < 64; i++) {
    curveBLD[i] = static_cast<int>(curveGAMMA[i]);
    /*curveBLD[i] = static_cast<int>(curveTCY[i] * curveRatio +
                                   curveGAMMA[i] * (1 - curveRatio));*/
  }
  const bool curveTCY_en = true;
  if (rTNR_SW.TNR_LE_GAMMA_EN) {
    rTNR_HW.TNR_LUMA_EE_CURVE_0.bits.TNR_LE_CURVE0 = curveBLD[0];
    rTNR_HW.TNR_LUMA_EE_CURVE_0.bits.TNR_LE_CURVE1 = curveBLD[1];
    rTNR_HW.TNR_LUMA_EE_CURVE_1.bits.TNR_LE_CURVE2 = curveBLD[2];
    rTNR_HW.TNR_LUMA_EE_CURVE_1.bits.TNR_LE_CURVE3 = curveBLD[3];
    rTNR_HW.TNR_LUMA_EE_CURVE_2.bits.TNR_LE_CURVE4 = curveBLD[4];
    rTNR_HW.TNR_LUMA_EE_CURVE_2.bits.TNR_LE_CURVE5 = curveBLD[5];
    rTNR_HW.TNR_LUMA_EE_CURVE_3.bits.TNR_LE_CURVE6 = curveBLD[6];
    rTNR_HW.TNR_LUMA_EE_CURVE_3.bits.TNR_LE_CURVE7 = curveBLD[7];
    rTNR_HW.TNR_LUMA_EE_CURVE_4.bits.TNR_LE_CURVE8 = curveBLD[8];
    rTNR_HW.TNR_LUMA_EE_CURVE_4.bits.TNR_LE_CURVE9 = curveBLD[9];
    rTNR_HW.TNR_LUMA_EE_CURVE_5.bits.TNR_LE_CURVE10 = curveBLD[10];
    rTNR_HW.TNR_LUMA_EE_CURVE_5.bits.TNR_LE_CURVE11 = curveBLD[11];
    rTNR_HW.TNR_LUMA_EE_CURVE_6.bits.TNR_LE_CURVE12 = curveBLD[12];
    rTNR_HW.TNR_LUMA_EE_CURVE_6.bits.TNR_LE_CURVE13 = curveBLD[13];
    rTNR_HW.TNR_LUMA_EE_CURVE_7.bits.TNR_LE_CURVE14 = curveBLD[14];
    rTNR_HW.TNR_LUMA_EE_CURVE_7.bits.TNR_LE_CURVE15 = curveBLD[15];
    rTNR_HW.TNR_LUMA_EE_CURVE_8.bits.TNR_LE_CURVE16 = curveBLD[16];
    rTNR_HW.TNR_LUMA_EE_CURVE_8.bits.TNR_LE_CURVE17 = curveBLD[17];
    rTNR_HW.TNR_LUMA_EE_CURVE_9.bits.TNR_LE_CURVE18 = curveBLD[18];
    rTNR_HW.TNR_LUMA_EE_CURVE_9.bits.TNR_LE_CURVE19 = curveBLD[19];
    rTNR_HW.TNR_LUMA_EE_CURVE_10.bits.TNR_LE_CURVE20 = curveBLD[20];
    rTNR_HW.TNR_LUMA_EE_CURVE_10.bits.TNR_LE_CURVE21 = curveBLD[21];
    rTNR_HW.TNR_LUMA_EE_CURVE_11.bits.TNR_LE_CURVE22 = curveBLD[22];
    rTNR_HW.TNR_LUMA_EE_CURVE_11.bits.TNR_LE_CURVE23 = curveBLD[23];
    rTNR_HW.TNR_LUMA_EE_CURVE_12.bits.TNR_LE_CURVE24 = curveBLD[24];
    rTNR_HW.TNR_LUMA_EE_CURVE_12.bits.TNR_LE_CURVE25 = curveBLD[25];
    rTNR_HW.TNR_LUMA_EE_CURVE_13.bits.TNR_LE_CURVE26 = curveBLD[26];
    rTNR_HW.TNR_LUMA_EE_CURVE_13.bits.TNR_LE_CURVE27 = curveBLD[27];
    rTNR_HW.TNR_LUMA_EE_CURVE_14.bits.TNR_LE_CURVE28 = curveBLD[28];
    rTNR_HW.TNR_LUMA_EE_CURVE_14.bits.TNR_LE_CURVE29 = curveBLD[29];
    rTNR_HW.TNR_LUMA_EE_CURVE_15.bits.TNR_LE_CURVE30 = curveBLD[30];
    rTNR_HW.TNR_LUMA_EE_CURVE_15.bits.TNR_LE_CURVE31 = curveBLD[31];
    rTNR_HW.TNR_LUMA_EE_CURVE_16.bits.TNR_LE_CURVE32 = curveBLD[32];
    rTNR_HW.TNR_LUMA_EE_CURVE_16.bits.TNR_LE_CURVE33 = curveBLD[33];
    rTNR_HW.TNR_LUMA_EE_CURVE_17.bits.TNR_LE_CURVE34 = curveBLD[34];
    rTNR_HW.TNR_LUMA_EE_CURVE_17.bits.TNR_LE_CURVE35 = curveBLD[35];
    rTNR_HW.TNR_LUMA_EE_CURVE_18.bits.TNR_LE_CURVE36 = curveBLD[36];
    rTNR_HW.TNR_LUMA_EE_CURVE_18.bits.TNR_LE_CURVE37 = curveBLD[37];
    rTNR_HW.TNR_LUMA_EE_CURVE_19.bits.TNR_LE_CURVE38 = curveBLD[38];
    rTNR_HW.TNR_LUMA_EE_CURVE_19.bits.TNR_LE_CURVE39 = curveBLD[39];
    rTNR_HW.TNR_LUMA_EE_CURVE_20.bits.TNR_LE_CURVE40 = curveBLD[40];
    rTNR_HW.TNR_LUMA_EE_CURVE_20.bits.TNR_LE_CURVE41 = curveBLD[41];
    rTNR_HW.TNR_LUMA_EE_CURVE_21.bits.TNR_LE_CURVE42 = curveBLD[42];
    rTNR_HW.TNR_LUMA_EE_CURVE_21.bits.TNR_LE_CURVE43 = curveBLD[43];
    rTNR_HW.TNR_LUMA_EE_CURVE_22.bits.TNR_LE_CURVE44 = curveBLD[44];
    rTNR_HW.TNR_LUMA_EE_CURVE_22.bits.TNR_LE_CURVE45 = curveBLD[45];
    rTNR_HW.TNR_LUMA_EE_CURVE_23.bits.TNR_LE_CURVE46 = curveBLD[46];
    rTNR_HW.TNR_LUMA_EE_CURVE_23.bits.TNR_LE_CURVE47 = curveBLD[47];
    rTNR_HW.TNR_LUMA_EE_CURVE_24.bits.TNR_LE_CURVE48 = curveBLD[48];
    rTNR_HW.TNR_LUMA_EE_CURVE_24.bits.TNR_LE_CURVE49 = curveBLD[49];
    rTNR_HW.TNR_LUMA_EE_CURVE_25.bits.TNR_LE_CURVE50 = curveBLD[50];
    rTNR_HW.TNR_LUMA_EE_CURVE_25.bits.TNR_LE_CURVE51 = curveBLD[51];
    rTNR_HW.TNR_LUMA_EE_CURVE_26.bits.TNR_LE_CURVE52 = curveBLD[52];
    rTNR_HW.TNR_LUMA_EE_CURVE_26.bits.TNR_LE_CURVE53 = curveBLD[53];
    rTNR_HW.TNR_LUMA_EE_CURVE_27.bits.TNR_LE_CURVE54 = curveBLD[54];
    rTNR_HW.TNR_LUMA_EE_CURVE_27.bits.TNR_LE_CURVE55 = curveBLD[55];
    rTNR_HW.TNR_LUMA_EE_CURVE_28.bits.TNR_LE_CURVE56 = curveBLD[56];
    rTNR_HW.TNR_LUMA_EE_CURVE_28.bits.TNR_LE_CURVE57 = curveBLD[57];
    rTNR_HW.TNR_LUMA_EE_CURVE_29.bits.TNR_LE_CURVE58 = curveBLD[58];
    rTNR_HW.TNR_LUMA_EE_CURVE_29.bits.TNR_LE_CURVE59 = curveBLD[59];
    rTNR_HW.TNR_LUMA_EE_CURVE_30.bits.TNR_LE_CURVE60 = curveBLD[60];
    rTNR_HW.TNR_LUMA_EE_CURVE_30.bits.TNR_LE_CURVE61 = curveBLD[61];
    rTNR_HW.TNR_LUMA_EE_CURVE_31.bits.TNR_LE_CURVE62 = curveBLD[62];
    rTNR_HW.TNR_LUMA_EE_CURVE_31.bits.TNR_LE_CURVE63 = curveBLD[63];
  } else if (curveTCY_en) {
    /*rTNR_HW.TNR_LUMA_EE_CURVE_0.bits.TNR_LE_CURVE0 = curveTCY[0];
    rTNR_HW.TNR_LUMA_EE_CURVE_0.bits.TNR_LE_CURVE1 = curveTCY[1];
    rTNR_HW.TNR_LUMA_EE_CURVE_1.bits.TNR_LE_CURVE2 = curveTCY[2];
    rTNR_HW.TNR_LUMA_EE_CURVE_1.bits.TNR_LE_CURVE3 = curveTCY[3];
    rTNR_HW.TNR_LUMA_EE_CURVE_2.bits.TNR_LE_CURVE4 = curveTCY[4];
    rTNR_HW.TNR_LUMA_EE_CURVE_2.bits.TNR_LE_CURVE5 = curveTCY[5];
    rTNR_HW.TNR_LUMA_EE_CURVE_3.bits.TNR_LE_CURVE6 = curveTCY[6];
    rTNR_HW.TNR_LUMA_EE_CURVE_3.bits.TNR_LE_CURVE7 = curveTCY[7];
    rTNR_HW.TNR_LUMA_EE_CURVE_4.bits.TNR_LE_CURVE8 = curveTCY[8];
    rTNR_HW.TNR_LUMA_EE_CURVE_4.bits.TNR_LE_CURVE9 = curveTCY[9];
    rTNR_HW.TNR_LUMA_EE_CURVE_5.bits.TNR_LE_CURVE10 = curveTCY[10];
    rTNR_HW.TNR_LUMA_EE_CURVE_5.bits.TNR_LE_CURVE11 = curveTCY[11];
    rTNR_HW.TNR_LUMA_EE_CURVE_6.bits.TNR_LE_CURVE12 = curveTCY[12];
    rTNR_HW.TNR_LUMA_EE_CURVE_6.bits.TNR_LE_CURVE13 = curveTCY[13];
    rTNR_HW.TNR_LUMA_EE_CURVE_7.bits.TNR_LE_CURVE14 = curveTCY[14];
    rTNR_HW.TNR_LUMA_EE_CURVE_7.bits.TNR_LE_CURVE15 = curveTCY[15];
    rTNR_HW.TNR_LUMA_EE_CURVE_8.bits.TNR_LE_CURVE16 = curveTCY[16];
    rTNR_HW.TNR_LUMA_EE_CURVE_8.bits.TNR_LE_CURVE17 = curveTCY[17];
    rTNR_HW.TNR_LUMA_EE_CURVE_9.bits.TNR_LE_CURVE18 = curveTCY[18];
    rTNR_HW.TNR_LUMA_EE_CURVE_9.bits.TNR_LE_CURVE19 = curveTCY[19];
    rTNR_HW.TNR_LUMA_EE_CURVE_10.bits.TNR_LE_CURVE20 = curveTCY[20];
    rTNR_HW.TNR_LUMA_EE_CURVE_10.bits.TNR_LE_CURVE21 = curveTCY[21];
    rTNR_HW.TNR_LUMA_EE_CURVE_11.bits.TNR_LE_CURVE22 = curveTCY[22];
    rTNR_HW.TNR_LUMA_EE_CURVE_11.bits.TNR_LE_CURVE23 = curveTCY[23];
    rTNR_HW.TNR_LUMA_EE_CURVE_12.bits.TNR_LE_CURVE24 = curveTCY[24];
    rTNR_HW.TNR_LUMA_EE_CURVE_12.bits.TNR_LE_CURVE25 = curveTCY[25];
    rTNR_HW.TNR_LUMA_EE_CURVE_13.bits.TNR_LE_CURVE26 = curveTCY[26];
    rTNR_HW.TNR_LUMA_EE_CURVE_13.bits.TNR_LE_CURVE27 = curveTCY[27];
    rTNR_HW.TNR_LUMA_EE_CURVE_14.bits.TNR_LE_CURVE28 = curveTCY[28];
    rTNR_HW.TNR_LUMA_EE_CURVE_14.bits.TNR_LE_CURVE29 = curveTCY[29];
    rTNR_HW.TNR_LUMA_EE_CURVE_15.bits.TNR_LE_CURVE30 = curveTCY[30];
    rTNR_HW.TNR_LUMA_EE_CURVE_15.bits.TNR_LE_CURVE31 = curveTCY[31];
    rTNR_HW.TNR_LUMA_EE_CURVE_16.bits.TNR_LE_CURVE32 = curveTCY[32];
    rTNR_HW.TNR_LUMA_EE_CURVE_16.bits.TNR_LE_CURVE33 = curveTCY[33];
    rTNR_HW.TNR_LUMA_EE_CURVE_17.bits.TNR_LE_CURVE34 = curveTCY[34];
    rTNR_HW.TNR_LUMA_EE_CURVE_17.bits.TNR_LE_CURVE35 = curveTCY[35];
    rTNR_HW.TNR_LUMA_EE_CURVE_18.bits.TNR_LE_CURVE36 = curveTCY[36];
    rTNR_HW.TNR_LUMA_EE_CURVE_18.bits.TNR_LE_CURVE37 = curveTCY[37];
    rTNR_HW.TNR_LUMA_EE_CURVE_19.bits.TNR_LE_CURVE38 = curveTCY[38];
    rTNR_HW.TNR_LUMA_EE_CURVE_19.bits.TNR_LE_CURVE39 = curveTCY[39];
    rTNR_HW.TNR_LUMA_EE_CURVE_20.bits.TNR_LE_CURVE40 = curveTCY[40];
    rTNR_HW.TNR_LUMA_EE_CURVE_20.bits.TNR_LE_CURVE41 = curveTCY[41];
    rTNR_HW.TNR_LUMA_EE_CURVE_21.bits.TNR_LE_CURVE42 = curveTCY[42];
    rTNR_HW.TNR_LUMA_EE_CURVE_21.bits.TNR_LE_CURVE43 = curveTCY[43];
    rTNR_HW.TNR_LUMA_EE_CURVE_22.bits.TNR_LE_CURVE44 = curveTCY[44];
    rTNR_HW.TNR_LUMA_EE_CURVE_22.bits.TNR_LE_CURVE45 = curveTCY[45];
    rTNR_HW.TNR_LUMA_EE_CURVE_23.bits.TNR_LE_CURVE46 = curveTCY[46];
    rTNR_HW.TNR_LUMA_EE_CURVE_23.bits.TNR_LE_CURVE47 = curveTCY[47];
    rTNR_HW.TNR_LUMA_EE_CURVE_24.bits.TNR_LE_CURVE48 = curveTCY[48];
    rTNR_HW.TNR_LUMA_EE_CURVE_24.bits.TNR_LE_CURVE49 = curveTCY[49];
    rTNR_HW.TNR_LUMA_EE_CURVE_25.bits.TNR_LE_CURVE50 = curveTCY[50];
    rTNR_HW.TNR_LUMA_EE_CURVE_25.bits.TNR_LE_CURVE51 = curveTCY[51];
    rTNR_HW.TNR_LUMA_EE_CURVE_26.bits.TNR_LE_CURVE52 = curveTCY[52];
    rTNR_HW.TNR_LUMA_EE_CURVE_26.bits.TNR_LE_CURVE53 = curveTCY[53];
    rTNR_HW.TNR_LUMA_EE_CURVE_27.bits.TNR_LE_CURVE54 = curveTCY[54];
    rTNR_HW.TNR_LUMA_EE_CURVE_27.bits.TNR_LE_CURVE55 = curveTCY[55];
    rTNR_HW.TNR_LUMA_EE_CURVE_28.bits.TNR_LE_CURVE56 = curveTCY[56];
    rTNR_HW.TNR_LUMA_EE_CURVE_28.bits.TNR_LE_CURVE57 = curveTCY[57];
    rTNR_HW.TNR_LUMA_EE_CURVE_29.bits.TNR_LE_CURVE58 = curveTCY[58];
    rTNR_HW.TNR_LUMA_EE_CURVE_29.bits.TNR_LE_CURVE59 = curveTCY[59];
    rTNR_HW.TNR_LUMA_EE_CURVE_30.bits.TNR_LE_CURVE60 = curveTCY[60];
    rTNR_HW.TNR_LUMA_EE_CURVE_30.bits.TNR_LE_CURVE61 = curveTCY[61];
    rTNR_HW.TNR_LUMA_EE_CURVE_31.bits.TNR_LE_CURVE62 = curveTCY[62];
    rTNR_HW.TNR_LUMA_EE_CURVE_31.bits.TNR_LE_CURVE63 = curveTCY[63];*/

    rTNR_HW.TNR_LUMA_EE_CURVE_0.bits.TNR_LE_CURVE0 = 0;
    rTNR_HW.TNR_LUMA_EE_CURVE_0.bits.TNR_LE_CURVE1 = 4;
    rTNR_HW.TNR_LUMA_EE_CURVE_1.bits.TNR_LE_CURVE2 = 8;
    rTNR_HW.TNR_LUMA_EE_CURVE_1.bits.TNR_LE_CURVE3 = 12;
    rTNR_HW.TNR_LUMA_EE_CURVE_2.bits.TNR_LE_CURVE4 = 16;
    rTNR_HW.TNR_LUMA_EE_CURVE_2.bits.TNR_LE_CURVE5 = 20;
    rTNR_HW.TNR_LUMA_EE_CURVE_3.bits.TNR_LE_CURVE6 = 24;
    rTNR_HW.TNR_LUMA_EE_CURVE_3.bits.TNR_LE_CURVE7 = 28;
    rTNR_HW.TNR_LUMA_EE_CURVE_4.bits.TNR_LE_CURVE8 = 32;
    rTNR_HW.TNR_LUMA_EE_CURVE_4.bits.TNR_LE_CURVE9 = 36;
    rTNR_HW.TNR_LUMA_EE_CURVE_5.bits.TNR_LE_CURVE10 = 40;
    rTNR_HW.TNR_LUMA_EE_CURVE_5.bits.TNR_LE_CURVE11 = 44;
    rTNR_HW.TNR_LUMA_EE_CURVE_6.bits.TNR_LE_CURVE12 = 48;
    rTNR_HW.TNR_LUMA_EE_CURVE_6.bits.TNR_LE_CURVE13 = 52;
    rTNR_HW.TNR_LUMA_EE_CURVE_7.bits.TNR_LE_CURVE14 = 56;
    rTNR_HW.TNR_LUMA_EE_CURVE_7.bits.TNR_LE_CURVE15 = 60;
    rTNR_HW.TNR_LUMA_EE_CURVE_8.bits.TNR_LE_CURVE16 = 64;
    rTNR_HW.TNR_LUMA_EE_CURVE_8.bits.TNR_LE_CURVE17 = 68;
    rTNR_HW.TNR_LUMA_EE_CURVE_9.bits.TNR_LE_CURVE18 = 72;
    rTNR_HW.TNR_LUMA_EE_CURVE_9.bits.TNR_LE_CURVE19 = 76;
    rTNR_HW.TNR_LUMA_EE_CURVE_10.bits.TNR_LE_CURVE20 = 80;
    rTNR_HW.TNR_LUMA_EE_CURVE_10.bits.TNR_LE_CURVE21 = 84;
    rTNR_HW.TNR_LUMA_EE_CURVE_11.bits.TNR_LE_CURVE22 = 88;
    rTNR_HW.TNR_LUMA_EE_CURVE_11.bits.TNR_LE_CURVE23 = 92;
    rTNR_HW.TNR_LUMA_EE_CURVE_12.bits.TNR_LE_CURVE24 = 96;
    rTNR_HW.TNR_LUMA_EE_CURVE_12.bits.TNR_LE_CURVE25 = 100;
    rTNR_HW.TNR_LUMA_EE_CURVE_13.bits.TNR_LE_CURVE26 = 104;
    rTNR_HW.TNR_LUMA_EE_CURVE_13.bits.TNR_LE_CURVE27 = 108;
    rTNR_HW.TNR_LUMA_EE_CURVE_14.bits.TNR_LE_CURVE28 = 112;
    rTNR_HW.TNR_LUMA_EE_CURVE_14.bits.TNR_LE_CURVE29 = 116;
    rTNR_HW.TNR_LUMA_EE_CURVE_15.bits.TNR_LE_CURVE30 = 120;
    rTNR_HW.TNR_LUMA_EE_CURVE_15.bits.TNR_LE_CURVE31 = 124;
    rTNR_HW.TNR_LUMA_EE_CURVE_16.bits.TNR_LE_CURVE32 = 128;
    rTNR_HW.TNR_LUMA_EE_CURVE_16.bits.TNR_LE_CURVE33 = 132;
    rTNR_HW.TNR_LUMA_EE_CURVE_17.bits.TNR_LE_CURVE34 = 136;
    rTNR_HW.TNR_LUMA_EE_CURVE_17.bits.TNR_LE_CURVE35 = 140;
    rTNR_HW.TNR_LUMA_EE_CURVE_18.bits.TNR_LE_CURVE36 = 144;
    rTNR_HW.TNR_LUMA_EE_CURVE_18.bits.TNR_LE_CURVE37 = 148;
    rTNR_HW.TNR_LUMA_EE_CURVE_19.bits.TNR_LE_CURVE38 = 152;
    rTNR_HW.TNR_LUMA_EE_CURVE_19.bits.TNR_LE_CURVE39 = 156;
    rTNR_HW.TNR_LUMA_EE_CURVE_20.bits.TNR_LE_CURVE40 = 160;
    rTNR_HW.TNR_LUMA_EE_CURVE_20.bits.TNR_LE_CURVE41 = 164;
    rTNR_HW.TNR_LUMA_EE_CURVE_21.bits.TNR_LE_CURVE42 = 168;
    rTNR_HW.TNR_LUMA_EE_CURVE_21.bits.TNR_LE_CURVE43 = 172;
    rTNR_HW.TNR_LUMA_EE_CURVE_22.bits.TNR_LE_CURVE44 = 176;
    rTNR_HW.TNR_LUMA_EE_CURVE_22.bits.TNR_LE_CURVE45 = 180;
    rTNR_HW.TNR_LUMA_EE_CURVE_23.bits.TNR_LE_CURVE46 = 184;
    rTNR_HW.TNR_LUMA_EE_CURVE_23.bits.TNR_LE_CURVE47 = 188;
    rTNR_HW.TNR_LUMA_EE_CURVE_24.bits.TNR_LE_CURVE48 = 192;
    rTNR_HW.TNR_LUMA_EE_CURVE_24.bits.TNR_LE_CURVE49 = 196;
    rTNR_HW.TNR_LUMA_EE_CURVE_25.bits.TNR_LE_CURVE50 = 200;
    rTNR_HW.TNR_LUMA_EE_CURVE_25.bits.TNR_LE_CURVE51 = 204;
    rTNR_HW.TNR_LUMA_EE_CURVE_26.bits.TNR_LE_CURVE52 = 208;
    rTNR_HW.TNR_LUMA_EE_CURVE_26.bits.TNR_LE_CURVE53 = 212;
    rTNR_HW.TNR_LUMA_EE_CURVE_27.bits.TNR_LE_CURVE54 = 216;
    rTNR_HW.TNR_LUMA_EE_CURVE_27.bits.TNR_LE_CURVE55 = 220;
    rTNR_HW.TNR_LUMA_EE_CURVE_28.bits.TNR_LE_CURVE56 = 224;
    rTNR_HW.TNR_LUMA_EE_CURVE_28.bits.TNR_LE_CURVE57 = 228;
    rTNR_HW.TNR_LUMA_EE_CURVE_29.bits.TNR_LE_CURVE58 = 232;
    rTNR_HW.TNR_LUMA_EE_CURVE_29.bits.TNR_LE_CURVE59 = 236;
    rTNR_HW.TNR_LUMA_EE_CURVE_30.bits.TNR_LE_CURVE60 = 240;
    rTNR_HW.TNR_LUMA_EE_CURVE_30.bits.TNR_LE_CURVE61 = 244;
    rTNR_HW.TNR_LUMA_EE_CURVE_31.bits.TNR_LE_CURVE62 = 248;
    rTNR_HW.TNR_LUMA_EE_CURVE_31.bits.TNR_LE_CURVE63 = 252;
  }

  rTNR_HW.TNR_SATUR_ENHANCEMENT.bits.TNR_SE_EN = rTNR_SW.TNR_SE_EN;
  int SE_curve[65] = {0};
  // TNR_RSV_E0: TNR_SE_STRENGTH
  int TNR_SE_STRENGTH = rTNR_SW.TNR_RSV_E0;
  for (int k = 0; k <= 64; k++) {
    SE_curve[k] =
        static_cast<int>(((TNR_SE_STRENGTH / 255.0) * pow(k / 8.0, 0.69) +
                          ((255 - TNR_SE_STRENGTH) / 255.0)) *
                         32);
  }
  rTNR_HW.TNR_SATUR_EE_CURVE0.bits.TNR_SE_CURVE0 = SE_curve[0];
  rTNR_HW.TNR_SATUR_EE_CURVE0.bits.TNR_SE_CURVE1 = SE_curve[1];
  rTNR_HW.TNR_SATUR_EE_CURVE0.bits.TNR_SE_CURVE2 = SE_curve[2];
  rTNR_HW.TNR_SATUR_EE_CURVE0.bits.TNR_SE_CURVE3 = SE_curve[3];
  rTNR_HW.TNR_SATUR_EE_CURVE1.bits.TNR_SE_CURVE4 = SE_curve[4];
  rTNR_HW.TNR_SATUR_EE_CURVE1.bits.TNR_SE_CURVE5 = SE_curve[5];
  rTNR_HW.TNR_SATUR_EE_CURVE1.bits.TNR_SE_CURVE6 = SE_curve[6];
  rTNR_HW.TNR_SATUR_EE_CURVE1.bits.TNR_SE_CURVE7 = SE_curve[7];
  rTNR_HW.TNR_SATUR_EE_CURVE2.bits.TNR_SE_CURVE8 = SE_curve[8];
  rTNR_HW.TNR_SATUR_EE_CURVE2.bits.TNR_SE_CURVE9 = SE_curve[9];
  rTNR_HW.TNR_SATUR_EE_CURVE2.bits.TNR_SE_CURVE10 = SE_curve[10];
  rTNR_HW.TNR_SATUR_EE_CURVE2.bits.TNR_SE_CURVE11 = SE_curve[11];
  rTNR_HW.TNR_SATUR_EE_CURVE3.bits.TNR_SE_CURVE12 = SE_curve[12];
  rTNR_HW.TNR_SATUR_EE_CURVE3.bits.TNR_SE_CURVE13 = SE_curve[13];
  rTNR_HW.TNR_SATUR_EE_CURVE3.bits.TNR_SE_CURVE14 = SE_curve[14];
  rTNR_HW.TNR_SATUR_EE_CURVE3.bits.TNR_SE_CURVE15 = SE_curve[15];
  rTNR_HW.TNR_SATUR_EE_CURVE4.bits.TNR_SE_CURVE16 = SE_curve[16];
  rTNR_HW.TNR_SATUR_EE_CURVE4.bits.TNR_SE_CURVE17 = SE_curve[17];
  rTNR_HW.TNR_SATUR_EE_CURVE4.bits.TNR_SE_CURVE18 = SE_curve[18];
  rTNR_HW.TNR_SATUR_EE_CURVE4.bits.TNR_SE_CURVE19 = SE_curve[19];
  rTNR_HW.TNR_SATUR_EE_CURVE5.bits.TNR_SE_CURVE20 = SE_curve[20];
  rTNR_HW.TNR_SATUR_EE_CURVE5.bits.TNR_SE_CURVE21 = SE_curve[21];
  rTNR_HW.TNR_SATUR_EE_CURVE5.bits.TNR_SE_CURVE22 = SE_curve[22];
  rTNR_HW.TNR_SATUR_EE_CURVE5.bits.TNR_SE_CURVE23 = SE_curve[23];
  rTNR_HW.TNR_SATUR_EE_CURVE6.bits.TNR_SE_CURVE24 = SE_curve[24];
  rTNR_HW.TNR_SATUR_EE_CURVE6.bits.TNR_SE_CURVE25 = SE_curve[25];
  rTNR_HW.TNR_SATUR_EE_CURVE6.bits.TNR_SE_CURVE26 = SE_curve[26];
  rTNR_HW.TNR_SATUR_EE_CURVE6.bits.TNR_SE_CURVE27 = SE_curve[27];
  rTNR_HW.TNR_SATUR_EE_CURVE7.bits.TNR_SE_CURVE28 = SE_curve[28];
  rTNR_HW.TNR_SATUR_EE_CURVE7.bits.TNR_SE_CURVE29 = SE_curve[29];
  rTNR_HW.TNR_SATUR_EE_CURVE7.bits.TNR_SE_CURVE30 = SE_curve[30];
  rTNR_HW.TNR_SATUR_EE_CURVE7.bits.TNR_SE_CURVE31 = SE_curve[31];
  rTNR_HW.TNR_SATUR_EE_CURVE8.bits.TNR_SE_CURVE32 = SE_curve[32];
  rTNR_HW.TNR_SATUR_EE_CURVE8.bits.TNR_SE_CURVE33 = SE_curve[33];
  rTNR_HW.TNR_SATUR_EE_CURVE8.bits.TNR_SE_CURVE34 = SE_curve[34];
  rTNR_HW.TNR_SATUR_EE_CURVE8.bits.TNR_SE_CURVE35 = SE_curve[35];
  rTNR_HW.TNR_SATUR_EE_CURVE9.bits.TNR_SE_CURVE36 = SE_curve[36];
  rTNR_HW.TNR_SATUR_EE_CURVE9.bits.TNR_SE_CURVE37 = SE_curve[37];
  rTNR_HW.TNR_SATUR_EE_CURVE9.bits.TNR_SE_CURVE38 = SE_curve[38];
  rTNR_HW.TNR_SATUR_EE_CURVE9.bits.TNR_SE_CURVE39 = SE_curve[39];
  rTNR_HW.TNR_SATUR_EE_CURVE10.bits.TNR_SE_CURVE40 = SE_curve[40];
  rTNR_HW.TNR_SATUR_EE_CURVE10.bits.TNR_SE_CURVE41 = SE_curve[41];
  rTNR_HW.TNR_SATUR_EE_CURVE10.bits.TNR_SE_CURVE42 = SE_curve[42];
  rTNR_HW.TNR_SATUR_EE_CURVE10.bits.TNR_SE_CURVE43 = SE_curve[43];
  rTNR_HW.TNR_SATUR_EE_CURVE11.bits.TNR_SE_CURVE44 = SE_curve[44];
  rTNR_HW.TNR_SATUR_EE_CURVE11.bits.TNR_SE_CURVE45 = SE_curve[45];
  rTNR_HW.TNR_SATUR_EE_CURVE11.bits.TNR_SE_CURVE46 = SE_curve[46];
  rTNR_HW.TNR_SATUR_EE_CURVE11.bits.TNR_SE_CURVE47 = SE_curve[47];
  rTNR_HW.TNR_SATUR_EE_CURVE12.bits.TNR_SE_CURVE48 = SE_curve[48];
  rTNR_HW.TNR_SATUR_EE_CURVE12.bits.TNR_SE_CURVE49 = SE_curve[49];
  rTNR_HW.TNR_SATUR_EE_CURVE12.bits.TNR_SE_CURVE50 = SE_curve[50];
  rTNR_HW.TNR_SATUR_EE_CURVE12.bits.TNR_SE_CURVE51 = SE_curve[51];
  rTNR_HW.TNR_SATUR_EE_CURVE13.bits.TNR_SE_CURVE52 = SE_curve[52];
  rTNR_HW.TNR_SATUR_EE_CURVE13.bits.TNR_SE_CURVE53 = SE_curve[53];
  rTNR_HW.TNR_SATUR_EE_CURVE13.bits.TNR_SE_CURVE54 = SE_curve[54];
  rTNR_HW.TNR_SATUR_EE_CURVE13.bits.TNR_SE_CURVE55 = SE_curve[55];
  rTNR_HW.TNR_SATUR_EE_CURVE14.bits.TNR_SE_CURVE56 = SE_curve[56];
  rTNR_HW.TNR_SATUR_EE_CURVE14.bits.TNR_SE_CURVE57 = SE_curve[57];
  rTNR_HW.TNR_SATUR_EE_CURVE14.bits.TNR_SE_CURVE58 = SE_curve[58];
  rTNR_HW.TNR_SATUR_EE_CURVE14.bits.TNR_SE_CURVE59 = SE_curve[59];
  rTNR_HW.TNR_SATUR_EE_CURVE15.bits.TNR_SE_CURVE60 = SE_curve[60];
  rTNR_HW.TNR_SATUR_EE_CURVE15.bits.TNR_SE_CURVE61 = SE_curve[61];
  rTNR_HW.TNR_SATUR_EE_CURVE15.bits.TNR_SE_CURVE62 = SE_curve[62];
  rTNR_HW.TNR_SATUR_EE_CURVE15.bits.TNR_SE_CURVE63 = SE_curve[63];
  rTNR_HW.TNR_SATUR_EE_CURVE16.bits.TNR_SE_CURVE64 = SE_curve[64];
  // ----------------------- Estimation stage -----------------------
  // Edge confidence
  if (scale_index >= 4) {
    rTNR_HW.TNR_EDGE_CONFIDENCE0.bits.TNR_EC_MASK_Y_SIZE = 0;   // 5x5
    rTNR_HW.TNR_EDGE_CONFIDENCE0.bits.TNR_EC_MASK_UV_SIZE = 0;  // 3x3
  } else if (scale_index >= 3) {
    rTNR_HW.TNR_EDGE_CONFIDENCE0.bits.TNR_EC_MASK_Y_SIZE = 1;   // 7x7
    rTNR_HW.TNR_EDGE_CONFIDENCE0.bits.TNR_EC_MASK_UV_SIZE = 0;  // 3x3
    // rTNR_HW.TNR_EDGE_CONFIDENCE0.bits.TNR_EC_MASK_Y_SIZE = 1;   // 7x7
    // rTNR_HW.TNR_EDGE_CONFIDENCE0.bits.TNR_EC_MASK_UV_SIZE = 1;  // 5x5
  } else if (scale_index >= 2) {
    rTNR_HW.TNR_EDGE_CONFIDENCE0.bits.TNR_EC_MASK_Y_SIZE = 1;   // 7x7
    rTNR_HW.TNR_EDGE_CONFIDENCE0.bits.TNR_EC_MASK_UV_SIZE = 1;  // 5x5
    // rTNR_HW.TNR_EDGE_CONFIDENCE0.bits.TNR_EC_MASK_Y_SIZE = 2;   // 9x9
    // rTNR_HW.TNR_EDGE_CONFIDENCE0.bits.TNR_EC_MASK_UV_SIZE = 1;  // 5x5
  } else {
    rTNR_HW.TNR_EDGE_CONFIDENCE0.bits.TNR_EC_MASK_Y_SIZE = 2;   // 9x9
    rTNR_HW.TNR_EDGE_CONFIDENCE0.bits.TNR_EC_MASK_UV_SIZE = 1;  // 5x5
    // rTNR_HW.TNR_EDGE_CONFIDENCE0.bits.TNR_EC_MASK_Y_SIZE = 3;   // Combined
    // rTNR_HW.TNR_EDGE_CONFIDENCE0.bits.TNR_EC_MASK_UV_SIZE = 2;  // Combined
  }
  rTNR_HW.TNR_EDGE_CONFIDENCE0.bits.TNR_EC_UV_RATE =
      CLIP(rTNR_SW.TNR_EC_UV_RATE, 0, 127);
  int EC_DOWN_RATE = rTNR_SW.TNR_EC_DOWN_RATE;
  int EC_LIMIT_RATE = rTNR_SW.TNR_EC_LIMIT_RATE;
  int TNR_EC_RATE_INV_TEMP = MAX(EC_LIMIT_RATE + scale_index * EC_DOWN_RATE, 1);
  rTNR_HW.TNR_EDGE_CONFIDENCE0.bits.TNR_EC_RATE_INV =
      CLIP((4096 + (TNR_EC_RATE_INV_TEMP >> 1)) / TNR_EC_RATE_INV_TEMP, 0, 511);
  rTNR_HW.TNR_EDGE_CONFIDENCE2.bits.TNR_EC_PRE_WEIGHT =
      CLIP(rTNR_SW.TNR_EC_PRE_WEIGHT, 0, 31);
  rTNR_HW.TNR_EDGE_CONFIDENCE2.bits.TNR_EC_CUR_WEIGHT =
      CLIP(rTNR_SW.TNR_EC_CUR_WEIGHT, 0, 31);
  rTNR_HW.TNR_MR_EC.bits.TNR_MR_EC_COEF0 = rTNR_SW.TNR_MR_EC_COEF0;
  rTNR_HW.TNR_MR_EC.bits.TNR_MR_EC_COEF1 = rTNR_SW.TNR_MR_EC_COEF1;
  rTNR_HW.TNR_MR_EC.bits.TNR_MR_EC_COEF2 = rTNR_SW.TNR_MR_EC_COEF2;

  // Texture confidence
  rTNR_HW.TNR_NEW_EDGE_CONF_0.bits.TNR_EG_4DIR_EN = rTNR_SW.TNR_EG_4DIR_EN;
  int EG_VAR_SCALE_INDEX_CUR = rTNR_SW.TNR_EG_VAR_SCALE_INDEX_CUR;
  int EG_VAR_SCALE_INDEX_PRE = rTNR_SW.TNR_EG_VAR_SCALE_INDEX_PRE;
  int EG_VAR_SCALE_VALUE_CUR = rTNR_SW.TNR_EG_VAR_SCALE_VALUE_CUR;
  int EG_VAR_SCALE_VALUE_PRE = rTNR_SW.TNR_EG_VAR_SCALE_VALUE_PRE;
  float EG_VAR_SCALE_RATE_INV_CUR =
      rTNR_SW.TNR_EG_VAR_SCALE_RATE_INV_CUR / 16.0;
  float EG_VAR_SCALE_RATE_INV_PRE =
      rTNR_SW.TNR_EG_VAR_SCALE_RATE_INV_PRE / 16.0;
  if (scale_index <= EG_VAR_SCALE_INDEX_CUR)
    rTNR_HW.TNR_EG_VAR_CUR_0.bits.TNR_EG_VAR_CUR_SCALE = EG_VAR_SCALE_VALUE_CUR;
  else
    rTNR_HW.TNR_EG_VAR_CUR_0.bits.TNR_EG_VAR_CUR_SCALE =
        static_cast<int>(static_cast<float>(EG_VAR_SCALE_VALUE_CUR) /
                             pow(EG_VAR_SCALE_RATE_INV_CUR, scale_index - 1) +
                         0.5);
  if (scale_index <= EG_VAR_SCALE_INDEX_PRE)
    rTNR_HW.TNR_EG_VAR_PRE_0.bits.TNR_EG_VAR_PRE_SCALE = EG_VAR_SCALE_VALUE_PRE;
  else
    rTNR_HW.TNR_EG_VAR_PRE_0.bits.TNR_EG_VAR_PRE_SCALE =
        static_cast<int>(static_cast<float>(EG_VAR_SCALE_VALUE_PRE) /
                             pow(EG_VAR_SCALE_RATE_INV_PRE, scale_index - 1) +
                         0.5);
  if (scale_index == 0) {
    rTNR_HW.TNR_EG_VAR_CUR_0.bits.TNR_EG_VAR_CUR_THD0 =
        CLIP(rTNR_SW.TNR_VAR_THD0_CUR_SCALE0, 0, 255);
    rTNR_HW.TNR_EG_VAR_CUR_0.bits.TNR_EG_VAR_CUR_THD1 =
        CLIP(rTNR_SW.TNR_VAR_THD1_CUR_SCALE0, 0, 255);
    rTNR_HW.TNR_EG_VAR_CUR_0.bits.TNR_EG_VAR_CUR_THD2 =
        CLIP(rTNR_SW.TNR_VAR_THD2_CUR_SCALE0, 0, 255);
    rTNR_HW.TNR_EG_VAR_CUR_1.bits.TNR_EG_VAR_CUR_THD3 =
        CLIP(rTNR_SW.TNR_VAR_THD3_CUR_SCALE0, 0, 255);
    rTNR_HW.TNR_EG_VAR_CUR_1.bits.TNR_EG_VAR_CUR_UB =
        CLIP(rTNR_SW.TNR_VAR_UB_CUR_SCALE0, 0, 255);

    rTNR_HW.TNR_EG_VAR_PRE_0.bits.TNR_EG_VAR_PRE_THD0 =
        CLIP(rTNR_SW.TNR_VAR_THD0_PRE_SCALE0, 0, 255);
    rTNR_HW.TNR_EG_VAR_PRE_0.bits.TNR_EG_VAR_PRE_THD1 =
        CLIP(rTNR_SW.TNR_VAR_THD1_PRE_SCALE0, 0, 255);
    rTNR_HW.TNR_EG_VAR_PRE_0.bits.TNR_EG_VAR_PRE_THD2 =
        CLIP(rTNR_SW.TNR_VAR_THD2_PRE_SCALE0, 0, 255);
    rTNR_HW.TNR_EG_VAR_PRE_1.bits.TNR_EG_VAR_PRE_THD3 =
        CLIP(rTNR_SW.TNR_VAR_THD3_PRE_SCALE0, 0, 255);
    rTNR_HW.TNR_EG_VAR_PRE_1.bits.TNR_EG_VAR_PRE_UB =
        CLIP(rTNR_SW.TNR_VAR_UB_PRE_SCALE0, 0, 255);
  } else if (scale_index == 1) {
    rTNR_HW.TNR_EG_VAR_CUR_0.bits.TNR_EG_VAR_CUR_THD0 =
        CLIP(rTNR_SW.TNR_VAR_THD0_CUR_SCALE1, 0, 255);
    rTNR_HW.TNR_EG_VAR_CUR_0.bits.TNR_EG_VAR_CUR_THD1 =
        CLIP(rTNR_SW.TNR_VAR_THD1_CUR_SCALE1, 0, 255);
    rTNR_HW.TNR_EG_VAR_CUR_0.bits.TNR_EG_VAR_CUR_THD2 =
        CLIP(rTNR_SW.TNR_VAR_THD2_CUR_SCALE1, 0, 255);
    rTNR_HW.TNR_EG_VAR_CUR_1.bits.TNR_EG_VAR_CUR_THD3 =
        CLIP(rTNR_SW.TNR_VAR_THD3_CUR_SCALE1, 0, 255);
    rTNR_HW.TNR_EG_VAR_CUR_1.bits.TNR_EG_VAR_CUR_UB =
        CLIP(rTNR_SW.TNR_VAR_UB_CUR_SCALE1, 0, 255);

    rTNR_HW.TNR_EG_VAR_PRE_0.bits.TNR_EG_VAR_PRE_THD0 =
        CLIP(rTNR_SW.TNR_VAR_THD0_PRE_SCALE1, 0, 255);
    rTNR_HW.TNR_EG_VAR_PRE_0.bits.TNR_EG_VAR_PRE_THD1 =
        CLIP(rTNR_SW.TNR_VAR_THD1_PRE_SCALE1, 0, 255);
    rTNR_HW.TNR_EG_VAR_PRE_0.bits.TNR_EG_VAR_PRE_THD2 =
        CLIP(rTNR_SW.TNR_VAR_THD2_PRE_SCALE1, 0, 255);
    rTNR_HW.TNR_EG_VAR_PRE_1.bits.TNR_EG_VAR_PRE_THD3 =
        CLIP(rTNR_SW.TNR_VAR_THD3_PRE_SCALE1, 0, 255);
    rTNR_HW.TNR_EG_VAR_PRE_1.bits.TNR_EG_VAR_PRE_UB =
        CLIP(rTNR_SW.TNR_VAR_UB_PRE_SCALE1, 0, 255);
  } else if (scale_index == 2) {
    rTNR_HW.TNR_EG_VAR_CUR_0.bits.TNR_EG_VAR_CUR_THD0 =
        CLIP(rTNR_SW.TNR_VAR_THD0_CUR_SCALE2, 0, 255);
    rTNR_HW.TNR_EG_VAR_CUR_0.bits.TNR_EG_VAR_CUR_THD1 =
        CLIP(rTNR_SW.TNR_VAR_THD1_CUR_SCALE2, 0, 255);
    rTNR_HW.TNR_EG_VAR_CUR_0.bits.TNR_EG_VAR_CUR_THD2 =
        CLIP(rTNR_SW.TNR_VAR_THD2_CUR_SCALE2, 0, 255);
    rTNR_HW.TNR_EG_VAR_CUR_1.bits.TNR_EG_VAR_CUR_THD3 =
        CLIP(rTNR_SW.TNR_VAR_THD3_CUR_SCALE2, 0, 255);
    rTNR_HW.TNR_EG_VAR_CUR_1.bits.TNR_EG_VAR_CUR_UB =
        CLIP(rTNR_SW.TNR_VAR_UB_CUR_SCALE2, 0, 255);

    rTNR_HW.TNR_EG_VAR_PRE_0.bits.TNR_EG_VAR_PRE_THD0 =
        CLIP(rTNR_SW.TNR_VAR_THD0_PRE_SCALE2, 0, 255);
    rTNR_HW.TNR_EG_VAR_PRE_0.bits.TNR_EG_VAR_PRE_THD1 =
        CLIP(rTNR_SW.TNR_VAR_THD1_PRE_SCALE2, 0, 255);
    rTNR_HW.TNR_EG_VAR_PRE_0.bits.TNR_EG_VAR_PRE_THD2 =
        CLIP(rTNR_SW.TNR_VAR_THD2_PRE_SCALE2, 0, 255);
    rTNR_HW.TNR_EG_VAR_PRE_1.bits.TNR_EG_VAR_PRE_THD3 =
        CLIP(rTNR_SW.TNR_VAR_THD3_PRE_SCALE2, 0, 255);
    rTNR_HW.TNR_EG_VAR_PRE_1.bits.TNR_EG_VAR_PRE_UB =
        CLIP(rTNR_SW.TNR_VAR_UB_PRE_SCALE2, 0, 255);
  } else if (scale_index == 3) {
    rTNR_HW.TNR_EG_VAR_CUR_0.bits.TNR_EG_VAR_CUR_THD0 =
        CLIP(rTNR_SW.TNR_VAR_THD0_CUR_SCALE3, 0, 255);
    rTNR_HW.TNR_EG_VAR_CUR_0.bits.TNR_EG_VAR_CUR_THD1 =
        CLIP(rTNR_SW.TNR_VAR_THD1_CUR_SCALE3, 0, 255);
    rTNR_HW.TNR_EG_VAR_CUR_0.bits.TNR_EG_VAR_CUR_THD2 =
        CLIP(rTNR_SW.TNR_VAR_THD2_CUR_SCALE3, 0, 255);
    rTNR_HW.TNR_EG_VAR_CUR_1.bits.TNR_EG_VAR_CUR_THD3 =
        CLIP(rTNR_SW.TNR_VAR_THD3_CUR_SCALE3, 0, 255);
    rTNR_HW.TNR_EG_VAR_CUR_1.bits.TNR_EG_VAR_CUR_UB =
        CLIP(rTNR_SW.TNR_VAR_UB_CUR_SCALE3, 0, 255);

    rTNR_HW.TNR_EG_VAR_PRE_0.bits.TNR_EG_VAR_PRE_THD0 =
        CLIP(rTNR_SW.TNR_VAR_THD0_PRE_SCALE3, 0, 255);
    rTNR_HW.TNR_EG_VAR_PRE_0.bits.TNR_EG_VAR_PRE_THD1 =
        CLIP(rTNR_SW.TNR_VAR_THD1_PRE_SCALE3, 0, 255);
    rTNR_HW.TNR_EG_VAR_PRE_0.bits.TNR_EG_VAR_PRE_THD2 =
        CLIP(rTNR_SW.TNR_VAR_THD2_PRE_SCALE3, 0, 255);
    rTNR_HW.TNR_EG_VAR_PRE_1.bits.TNR_EG_VAR_PRE_THD3 =
        CLIP(rTNR_SW.TNR_VAR_THD3_PRE_SCALE3, 0, 255);
    rTNR_HW.TNR_EG_VAR_PRE_1.bits.TNR_EG_VAR_PRE_UB =
        CLIP(rTNR_SW.TNR_VAR_UB_PRE_SCALE3, 0, 255);
  } else if (scale_index == 4) {
    rTNR_HW.TNR_EG_VAR_CUR_0.bits.TNR_EG_VAR_CUR_THD0 =
        CLIP(rTNR_SW.TNR_VAR_THD0_CUR_SCALE4, 0, 255);
    rTNR_HW.TNR_EG_VAR_CUR_0.bits.TNR_EG_VAR_CUR_THD1 =
        CLIP(rTNR_SW.TNR_VAR_THD1_CUR_SCALE4, 0, 255);
    rTNR_HW.TNR_EG_VAR_CUR_0.bits.TNR_EG_VAR_CUR_THD2 =
        CLIP(rTNR_SW.TNR_VAR_THD2_CUR_SCALE4, 0, 255);
    rTNR_HW.TNR_EG_VAR_CUR_1.bits.TNR_EG_VAR_CUR_THD3 =
        CLIP(rTNR_SW.TNR_VAR_THD3_CUR_SCALE4, 0, 255);
    rTNR_HW.TNR_EG_VAR_CUR_1.bits.TNR_EG_VAR_CUR_UB =
        CLIP(rTNR_SW.TNR_VAR_UB_CUR_SCALE4, 0, 255);

    rTNR_HW.TNR_EG_VAR_PRE_0.bits.TNR_EG_VAR_PRE_THD0 =
        CLIP(rTNR_SW.TNR_VAR_THD0_PRE_SCALE4, 0, 255);
    rTNR_HW.TNR_EG_VAR_PRE_0.bits.TNR_EG_VAR_PRE_THD1 =
        CLIP(rTNR_SW.TNR_VAR_THD1_PRE_SCALE4, 0, 255);
    rTNR_HW.TNR_EG_VAR_PRE_0.bits.TNR_EG_VAR_PRE_THD2 =
        CLIP(rTNR_SW.TNR_VAR_THD2_PRE_SCALE4, 0, 255);
    rTNR_HW.TNR_EG_VAR_PRE_1.bits.TNR_EG_VAR_PRE_THD3 =
        CLIP(rTNR_SW.TNR_VAR_THD3_PRE_SCALE4, 0, 255);
    rTNR_HW.TNR_EG_VAR_PRE_1.bits.TNR_EG_VAR_PRE_UB =
        CLIP(rTNR_SW.TNR_VAR_UB_PRE_SCALE4, 0, 255);
  } else {
    rTNR_HW.TNR_EG_VAR_CUR_0.bits.TNR_EG_VAR_CUR_THD0 =
        CLIP(rTNR_SW.TNR_VAR_THD0_CUR_SCALE5, 0, 255);
    rTNR_HW.TNR_EG_VAR_CUR_0.bits.TNR_EG_VAR_CUR_THD1 =
        CLIP(rTNR_SW.TNR_VAR_THD1_CUR_SCALE5, 0, 255);
    rTNR_HW.TNR_EG_VAR_CUR_0.bits.TNR_EG_VAR_CUR_THD2 =
        CLIP(rTNR_SW.TNR_VAR_THD2_CUR_SCALE5, 0, 255);
    rTNR_HW.TNR_EG_VAR_CUR_1.bits.TNR_EG_VAR_CUR_THD3 =
        CLIP(rTNR_SW.TNR_VAR_THD3_CUR_SCALE5, 0, 255);
    rTNR_HW.TNR_EG_VAR_CUR_1.bits.TNR_EG_VAR_CUR_UB =
        CLIP(rTNR_SW.TNR_VAR_UB_CUR_SCALE5, 0, 255);

    rTNR_HW.TNR_EG_VAR_PRE_0.bits.TNR_EG_VAR_PRE_THD0 =
        CLIP(rTNR_SW.TNR_VAR_THD0_PRE_SCALE5, 0, 255);
    rTNR_HW.TNR_EG_VAR_PRE_0.bits.TNR_EG_VAR_PRE_THD1 =
        CLIP(rTNR_SW.TNR_VAR_THD1_PRE_SCALE5, 0, 255);
    rTNR_HW.TNR_EG_VAR_PRE_0.bits.TNR_EG_VAR_PRE_THD2 =
        CLIP(rTNR_SW.TNR_VAR_THD2_PRE_SCALE5, 0, 255);
    rTNR_HW.TNR_EG_VAR_PRE_1.bits.TNR_EG_VAR_PRE_THD3 =
        CLIP(rTNR_SW.TNR_VAR_THD3_PRE_SCALE5, 0, 255);
    rTNR_HW.TNR_EG_VAR_PRE_1.bits.TNR_EG_VAR_PRE_UB =
        CLIP(rTNR_SW.TNR_VAR_UB_PRE_SCALE5, 0, 255);
  }
  // Slope01
  int TNR_EG_VAR_CUR_RATE_TEMP =
      MAX(rTNR_HW.TNR_EG_VAR_CUR_0.bits.TNR_EG_VAR_CUR_THD1 -
              rTNR_HW.TNR_EG_VAR_CUR_0.bits.TNR_EG_VAR_CUR_THD0,
          1);
  rTNR_HW.TNR_EG_VAR_CUR_2.bits.TNR_EG_VAR_CUR_RATE =
      (1024 * rTNR_HW.TNR_EG_VAR_CUR_1.bits.TNR_EG_VAR_CUR_UB +
       (TNR_EG_VAR_CUR_RATE_TEMP >> 1)) /
      TNR_EG_VAR_CUR_RATE_TEMP;
  int TNR_EG_VAR_PRE_RATE_TEMP =
      MAX(rTNR_HW.TNR_EG_VAR_PRE_0.bits.TNR_EG_VAR_PRE_THD1 -
              rTNR_HW.TNR_EG_VAR_PRE_0.bits.TNR_EG_VAR_PRE_THD0,
          1);
  rTNR_HW.TNR_EG_VAR_PRE_2.bits.TNR_EG_VAR_PRE_RATE =
      (1024 * rTNR_HW.TNR_EG_VAR_PRE_1.bits.TNR_EG_VAR_PRE_UB +
       (TNR_EG_VAR_PRE_RATE_TEMP >> 1)) /
      TNR_EG_VAR_PRE_RATE_TEMP;
  // Slope23
  int TNR_EG_VAR_CUR_UB_SLOPE_TEMP =
      MAX(rTNR_HW.TNR_EG_VAR_CUR_1.bits.TNR_EG_VAR_CUR_THD3 -
              rTNR_HW.TNR_EG_VAR_CUR_0.bits.TNR_EG_VAR_CUR_THD2,
          1);
  rTNR_HW.TNR_EG_VAR_CUR_2.bits.TNR_EG_VAR_CUR_UB_SLOPE =
      (1024 * rTNR_HW.TNR_EG_VAR_CUR_1.bits.TNR_EG_VAR_CUR_UB +
       (TNR_EG_VAR_CUR_UB_SLOPE_TEMP >> 1)) /
      TNR_EG_VAR_CUR_UB_SLOPE_TEMP;
  int TNR_EG_VAR_PRE_UB_SLOPE_TEMP =
      MAX(rTNR_HW.TNR_EG_VAR_PRE_1.bits.TNR_EG_VAR_PRE_THD3 -
              rTNR_HW.TNR_EG_VAR_PRE_0.bits.TNR_EG_VAR_PRE_THD2,
          1);
  rTNR_HW.TNR_EG_VAR_PRE_2.bits.TNR_EG_VAR_PRE_UB_SLOPE =
      (1024 * rTNR_HW.TNR_EG_VAR_PRE_1.bits.TNR_EG_VAR_PRE_UB +
       (TNR_EG_VAR_PRE_UB_SLOPE_TEMP >> 1)) /
      TNR_EG_VAR_PRE_UB_SLOPE_TEMP;
  rTNR_HW.TNR_EG_EDGE.bits.TNR_EG_EDGE_INTE = rTNR_SW.TNR_EG_EDGE_INTE;
  rTNR_HW.TNR_EG_EDGE.bits.TNR_EG_EDGE_RATE = rTNR_SW.TNR_EG_EDGE_RATE;
  rTNR_HW.TNR_EG_EDGE.bits.TNR_EG_EDGE_MODE = rTNR_SW.TNR_EG_EDGE_MODE;

  // Temporal difference
  rTNR_HW.TNR_NEW_EDGE_CONF_0.bits.TNR_EG_TD_RATE = rTNR_SW.TNR_EG_TD_RATE;

  // Global curve generation
  rTNR_HW.TNR_TEMPORAL.bits.TNR_GF_EN = rTNR_SW.TNR_GF_EN;    // For MFNR only
  int GF_LUMA_THD0 = rTNR_SW.TNR_GF_LUMA_THD0;                // For MFNR only
  int GF_LUMA_THD1 = rTNR_SW.TNR_GF_LUMA_THD1;                // For MFNR only
  int GF_EXP_MAX = rTNR_SW.TNR_GF_EXP_MAX;                    // For MFNR only
  int GF_EXP_MIN = rTNR_SW.TNR_GF_EXP_MIN;                    // For MFNR only
  int gf_scale_deg = CLIP(rTNR_SW.TNR_GF_SCALE_DEG, 0, 255);  // For MFNR only
  // ISP7
  GF_EXP_MAX =
      CLIP(GF_EXP_MAX - scale_index * gf_scale_deg, GF_EXP_MIN + 1, GF_EXP_MAX);
  GF_EXP_MIN = 1;  // Optional
  // ISP6s
  // GF_EXP_MAX = CLIP(GF_EXP_MAX + (frame_index * 2) -
  // scale_index * GF_EXP_MAX_DEGRATION, GF_EXP_MIN + 1, GF_EXP_MAX);
  rTNR_HW.TNR_GLOBAL_FREQUENCY_ANALYSIS0.bits.TNR_GF_LUMA_THD0 = GF_LUMA_THD0;
  rTNR_HW.TNR_GLOBAL_FREQUENCY_ANALYSIS0.bits.TNR_GF_LUMA_THD1 = GF_LUMA_THD1;
  rTNR_HW.TNR_GLOBAL_FREQUENCY_ANALYSIS1.bits.TNR_GF_EXP_MAX = GF_EXP_MAX;
  rTNR_HW.TNR_GLOBAL_FREQUENCY_ANALYSIS1.bits.TNR_GF_EXP_MIN = GF_EXP_MIN;
  // Slope
  int TNR_GF_EXP_MIN_SLOPE_TEMP = MAX(GF_LUMA_THD1 - GF_LUMA_THD0, 1);
  rTNR_HW.TNR_GLOBAL_FREQUENCY_ANALYSIS1.bits.TNR_GF_EXP_MIN_SLOPE = CLIP(
      (256 * (GF_EXP_MAX - GF_EXP_MIN) + (TNR_GF_EXP_MIN_SLOPE_TEMP >> 1)) /
          TNR_GF_EXP_MIN_SLOPE_TEMP,
      0, 511);

  if (scale_index_original == (scale_total - 2)) {
    for (int k = 0; k < 256; k++) {
      TNR_gfExpMax[k] = floor(pow((k / 255.0), GF_EXP_MAX) * 255);
      TNR_gfExpMin[k] = floor(pow((k / 255.0), GF_EXP_MIN) * 255);
    }
  }
  // TNR_GFMaxCurve
  {
    rTNR_HW.TNR_GF_EXP_CURVE_0.bits.TNR_GF_EXPMIN_CURVE0 = TNR_gfExpMin[0];
    rTNR_HW.TNR_GF_EXP_CURVE_1.bits.TNR_GF_EXPMIN_CURVE1 = TNR_gfExpMin[1];
    rTNR_HW.TNR_GF_EXP_CURVE_2.bits.TNR_GF_EXPMIN_CURVE2 = TNR_gfExpMin[2];
    rTNR_HW.TNR_GF_EXP_CURVE_3.bits.TNR_GF_EXPMIN_CURVE3 = TNR_gfExpMin[3];
    rTNR_HW.TNR_GF_EXP_CURVE_4.bits.TNR_GF_EXPMIN_CURVE4 = TNR_gfExpMin[4];
    rTNR_HW.TNR_GF_EXP_CURVE_5.bits.TNR_GF_EXPMIN_CURVE5 = TNR_gfExpMin[5];
    rTNR_HW.TNR_GF_EXP_CURVE_6.bits.TNR_GF_EXPMIN_CURVE6 = TNR_gfExpMin[6];
    rTNR_HW.TNR_GF_EXP_CURVE_7.bits.TNR_GF_EXPMIN_CURVE7 = TNR_gfExpMin[7];
    rTNR_HW.TNR_GF_EXP_CURVE_8.bits.TNR_GF_EXPMIN_CURVE8 = TNR_gfExpMin[8];
    rTNR_HW.TNR_GF_EXP_CURVE_9.bits.TNR_GF_EXPMIN_CURVE9 = TNR_gfExpMin[9];
    rTNR_HW.TNR_GF_EXP_CURVE_10.bits.TNR_GF_EXPMIN_CURVE10 = TNR_gfExpMin[10];
    rTNR_HW.TNR_GF_EXP_CURVE_11.bits.TNR_GF_EXPMIN_CURVE11 = TNR_gfExpMin[11];
    rTNR_HW.TNR_GF_EXP_CURVE_12.bits.TNR_GF_EXPMIN_CURVE12 = TNR_gfExpMin[12];
    rTNR_HW.TNR_GF_EXP_CURVE_13.bits.TNR_GF_EXPMIN_CURVE13 = TNR_gfExpMin[13];
    rTNR_HW.TNR_GF_EXP_CURVE_14.bits.TNR_GF_EXPMIN_CURVE14 = TNR_gfExpMin[14];
    rTNR_HW.TNR_GF_EXP_CURVE_15.bits.TNR_GF_EXPMIN_CURVE15 = TNR_gfExpMin[15];
    rTNR_HW.TNR_GF_EXP_CURVE_16.bits.TNR_GF_EXPMIN_CURVE16 = TNR_gfExpMin[16];
    rTNR_HW.TNR_GF_EXP_CURVE_17.bits.TNR_GF_EXPMIN_CURVE17 = TNR_gfExpMin[17];
    rTNR_HW.TNR_GF_EXP_CURVE_18.bits.TNR_GF_EXPMIN_CURVE18 = TNR_gfExpMin[18];
    rTNR_HW.TNR_GF_EXP_CURVE_19.bits.TNR_GF_EXPMIN_CURVE19 = TNR_gfExpMin[19];
    rTNR_HW.TNR_GF_EXP_CURVE_20.bits.TNR_GF_EXPMIN_CURVE20 = TNR_gfExpMin[20];
    rTNR_HW.TNR_GF_EXP_CURVE_21.bits.TNR_GF_EXPMIN_CURVE21 = TNR_gfExpMin[21];
    rTNR_HW.TNR_GF_EXP_CURVE_22.bits.TNR_GF_EXPMIN_CURVE22 = TNR_gfExpMin[22];
    rTNR_HW.TNR_GF_EXP_CURVE_23.bits.TNR_GF_EXPMIN_CURVE23 = TNR_gfExpMin[23];
    rTNR_HW.TNR_GF_EXP_CURVE_24.bits.TNR_GF_EXPMIN_CURVE24 = TNR_gfExpMin[24];
    rTNR_HW.TNR_GF_EXP_CURVE_25.bits.TNR_GF_EXPMIN_CURVE25 = TNR_gfExpMin[25];
    rTNR_HW.TNR_GF_EXP_CURVE_26.bits.TNR_GF_EXPMIN_CURVE26 = TNR_gfExpMin[26];
    rTNR_HW.TNR_GF_EXP_CURVE_27.bits.TNR_GF_EXPMIN_CURVE27 = TNR_gfExpMin[27];
    rTNR_HW.TNR_GF_EXP_CURVE_28.bits.TNR_GF_EXPMIN_CURVE28 = TNR_gfExpMin[28];
    rTNR_HW.TNR_GF_EXP_CURVE_29.bits.TNR_GF_EXPMIN_CURVE29 = TNR_gfExpMin[29];
    rTNR_HW.TNR_GF_EXP_CURVE_30.bits.TNR_GF_EXPMIN_CURVE30 = TNR_gfExpMin[30];
    rTNR_HW.TNR_GF_EXP_CURVE_31.bits.TNR_GF_EXPMIN_CURVE31 = TNR_gfExpMin[31];
    rTNR_HW.TNR_GF_EXP_CURVE_32.bits.TNR_GF_EXPMIN_CURVE32 = TNR_gfExpMin[32];
    rTNR_HW.TNR_GF_EXP_CURVE_33.bits.TNR_GF_EXPMIN_CURVE33 = TNR_gfExpMin[33];
    rTNR_HW.TNR_GF_EXP_CURVE_34.bits.TNR_GF_EXPMIN_CURVE34 = TNR_gfExpMin[34];
    rTNR_HW.TNR_GF_EXP_CURVE_35.bits.TNR_GF_EXPMIN_CURVE35 = TNR_gfExpMin[35];
    rTNR_HW.TNR_GF_EXP_CURVE_36.bits.TNR_GF_EXPMIN_CURVE36 = TNR_gfExpMin[36];
    rTNR_HW.TNR_GF_EXP_CURVE_37.bits.TNR_GF_EXPMIN_CURVE37 = TNR_gfExpMin[37];
    rTNR_HW.TNR_GF_EXP_CURVE_38.bits.TNR_GF_EXPMIN_CURVE38 = TNR_gfExpMin[38];
    rTNR_HW.TNR_GF_EXP_CURVE_39.bits.TNR_GF_EXPMIN_CURVE39 = TNR_gfExpMin[39];
    rTNR_HW.TNR_GF_EXP_CURVE_40.bits.TNR_GF_EXPMIN_CURVE40 = TNR_gfExpMin[40];
    rTNR_HW.TNR_GF_EXP_CURVE_41.bits.TNR_GF_EXPMIN_CURVE41 = TNR_gfExpMin[41];
    rTNR_HW.TNR_GF_EXP_CURVE_42.bits.TNR_GF_EXPMIN_CURVE42 = TNR_gfExpMin[42];
    rTNR_HW.TNR_GF_EXP_CURVE_43.bits.TNR_GF_EXPMIN_CURVE43 = TNR_gfExpMin[43];
    rTNR_HW.TNR_GF_EXP_CURVE_44.bits.TNR_GF_EXPMIN_CURVE44 = TNR_gfExpMin[44];
    rTNR_HW.TNR_GF_EXP_CURVE_45.bits.TNR_GF_EXPMIN_CURVE45 = TNR_gfExpMin[45];
    rTNR_HW.TNR_GF_EXP_CURVE_46.bits.TNR_GF_EXPMIN_CURVE46 = TNR_gfExpMin[46];
    rTNR_HW.TNR_GF_EXP_CURVE_47.bits.TNR_GF_EXPMIN_CURVE47 = TNR_gfExpMin[47];
    rTNR_HW.TNR_GF_EXP_CURVE_48.bits.TNR_GF_EXPMIN_CURVE48 = TNR_gfExpMin[48];
    rTNR_HW.TNR_GF_EXP_CURVE_49.bits.TNR_GF_EXPMIN_CURVE49 = TNR_gfExpMin[49];
    rTNR_HW.TNR_GF_EXP_CURVE_50.bits.TNR_GF_EXPMIN_CURVE50 = TNR_gfExpMin[50];
    rTNR_HW.TNR_GF_EXP_CURVE_51.bits.TNR_GF_EXPMIN_CURVE51 = TNR_gfExpMin[51];
    rTNR_HW.TNR_GF_EXP_CURVE_52.bits.TNR_GF_EXPMIN_CURVE52 = TNR_gfExpMin[52];
    rTNR_HW.TNR_GF_EXP_CURVE_53.bits.TNR_GF_EXPMIN_CURVE53 = TNR_gfExpMin[53];
    rTNR_HW.TNR_GF_EXP_CURVE_54.bits.TNR_GF_EXPMIN_CURVE54 = TNR_gfExpMin[54];
    rTNR_HW.TNR_GF_EXP_CURVE_55.bits.TNR_GF_EXPMIN_CURVE55 = TNR_gfExpMin[55];
    rTNR_HW.TNR_GF_EXP_CURVE_56.bits.TNR_GF_EXPMIN_CURVE56 = TNR_gfExpMin[56];
    rTNR_HW.TNR_GF_EXP_CURVE_57.bits.TNR_GF_EXPMIN_CURVE57 = TNR_gfExpMin[57];
    rTNR_HW.TNR_GF_EXP_CURVE_58.bits.TNR_GF_EXPMIN_CURVE58 = TNR_gfExpMin[58];
    rTNR_HW.TNR_GF_EXP_CURVE_59.bits.TNR_GF_EXPMIN_CURVE59 = TNR_gfExpMin[59];
    rTNR_HW.TNR_GF_EXP_CURVE_60.bits.TNR_GF_EXPMIN_CURVE60 = TNR_gfExpMin[60];
    rTNR_HW.TNR_GF_EXP_CURVE_61.bits.TNR_GF_EXPMIN_CURVE61 = TNR_gfExpMin[61];
    rTNR_HW.TNR_GF_EXP_CURVE_62.bits.TNR_GF_EXPMIN_CURVE62 = TNR_gfExpMin[62];
    rTNR_HW.TNR_GF_EXP_CURVE_63.bits.TNR_GF_EXPMIN_CURVE63 = TNR_gfExpMin[63];
    rTNR_HW.TNR_GF_EXP_CURVE_64.bits.TNR_GF_EXPMIN_CURVE64 = TNR_gfExpMin[64];
    rTNR_HW.TNR_GF_EXP_CURVE_65.bits.TNR_GF_EXPMIN_CURVE65 = TNR_gfExpMin[65];
    rTNR_HW.TNR_GF_EXP_CURVE_66.bits.TNR_GF_EXPMIN_CURVE66 = TNR_gfExpMin[66];
    rTNR_HW.TNR_GF_EXP_CURVE_67.bits.TNR_GF_EXPMIN_CURVE67 = TNR_gfExpMin[67];
    rTNR_HW.TNR_GF_EXP_CURVE_68.bits.TNR_GF_EXPMIN_CURVE68 = TNR_gfExpMin[68];
    rTNR_HW.TNR_GF_EXP_CURVE_69.bits.TNR_GF_EXPMIN_CURVE69 = TNR_gfExpMin[69];
    rTNR_HW.TNR_GF_EXP_CURVE_70.bits.TNR_GF_EXPMIN_CURVE70 = TNR_gfExpMin[70];
    rTNR_HW.TNR_GF_EXP_CURVE_71.bits.TNR_GF_EXPMIN_CURVE71 = TNR_gfExpMin[71];
    rTNR_HW.TNR_GF_EXP_CURVE_72.bits.TNR_GF_EXPMIN_CURVE72 = TNR_gfExpMin[72];
    rTNR_HW.TNR_GF_EXP_CURVE_73.bits.TNR_GF_EXPMIN_CURVE73 = TNR_gfExpMin[73];
    rTNR_HW.TNR_GF_EXP_CURVE_74.bits.TNR_GF_EXPMIN_CURVE74 = TNR_gfExpMin[74];
    rTNR_HW.TNR_GF_EXP_CURVE_75.bits.TNR_GF_EXPMIN_CURVE75 = TNR_gfExpMin[75];
    rTNR_HW.TNR_GF_EXP_CURVE_76.bits.TNR_GF_EXPMIN_CURVE76 = TNR_gfExpMin[76];
    rTNR_HW.TNR_GF_EXP_CURVE_77.bits.TNR_GF_EXPMIN_CURVE77 = TNR_gfExpMin[77];
    rTNR_HW.TNR_GF_EXP_CURVE_78.bits.TNR_GF_EXPMIN_CURVE78 = TNR_gfExpMin[78];
    rTNR_HW.TNR_GF_EXP_CURVE_79.bits.TNR_GF_EXPMIN_CURVE79 = TNR_gfExpMin[79];
    rTNR_HW.TNR_GF_EXP_CURVE_80.bits.TNR_GF_EXPMIN_CURVE80 = TNR_gfExpMin[80];
    rTNR_HW.TNR_GF_EXP_CURVE_81.bits.TNR_GF_EXPMIN_CURVE81 = TNR_gfExpMin[81];
    rTNR_HW.TNR_GF_EXP_CURVE_82.bits.TNR_GF_EXPMIN_CURVE82 = TNR_gfExpMin[82];
    rTNR_HW.TNR_GF_EXP_CURVE_83.bits.TNR_GF_EXPMIN_CURVE83 = TNR_gfExpMin[83];
    rTNR_HW.TNR_GF_EXP_CURVE_84.bits.TNR_GF_EXPMIN_CURVE84 = TNR_gfExpMin[84];
    rTNR_HW.TNR_GF_EXP_CURVE_85.bits.TNR_GF_EXPMIN_CURVE85 = TNR_gfExpMin[85];
    rTNR_HW.TNR_GF_EXP_CURVE_86.bits.TNR_GF_EXPMIN_CURVE86 = TNR_gfExpMin[86];
    rTNR_HW.TNR_GF_EXP_CURVE_87.bits.TNR_GF_EXPMIN_CURVE87 = TNR_gfExpMin[87];
    rTNR_HW.TNR_GF_EXP_CURVE_88.bits.TNR_GF_EXPMIN_CURVE88 = TNR_gfExpMin[88];
    rTNR_HW.TNR_GF_EXP_CURVE_89.bits.TNR_GF_EXPMIN_CURVE89 = TNR_gfExpMin[89];
    rTNR_HW.TNR_GF_EXP_CURVE_90.bits.TNR_GF_EXPMIN_CURVE90 = TNR_gfExpMin[90];
    rTNR_HW.TNR_GF_EXP_CURVE_91.bits.TNR_GF_EXPMIN_CURVE91 = TNR_gfExpMin[91];
    rTNR_HW.TNR_GF_EXP_CURVE_92.bits.TNR_GF_EXPMIN_CURVE92 = TNR_gfExpMin[92];
    rTNR_HW.TNR_GF_EXP_CURVE_93.bits.TNR_GF_EXPMIN_CURVE93 = TNR_gfExpMin[93];
    rTNR_HW.TNR_GF_EXP_CURVE_94.bits.TNR_GF_EXPMIN_CURVE94 = TNR_gfExpMin[94];
    rTNR_HW.TNR_GF_EXP_CURVE_95.bits.TNR_GF_EXPMIN_CURVE95 = TNR_gfExpMin[95];
    rTNR_HW.TNR_GF_EXP_CURVE_96.bits.TNR_GF_EXPMIN_CURVE96 = TNR_gfExpMin[96];
    rTNR_HW.TNR_GF_EXP_CURVE_97.bits.TNR_GF_EXPMIN_CURVE97 = TNR_gfExpMin[97];
    rTNR_HW.TNR_GF_EXP_CURVE_98.bits.TNR_GF_EXPMIN_CURVE98 = TNR_gfExpMin[98];
    rTNR_HW.TNR_GF_EXP_CURVE_99.bits.TNR_GF_EXPMIN_CURVE99 = TNR_gfExpMin[99];
    rTNR_HW.TNR_GF_EXP_CURVE_100.bits.TNR_GF_EXPMIN_CURVE100 =
        TNR_gfExpMin[100];
    rTNR_HW.TNR_GF_EXP_CURVE_101.bits.TNR_GF_EXPMIN_CURVE101 =
        TNR_gfExpMin[101];
    rTNR_HW.TNR_GF_EXP_CURVE_102.bits.TNR_GF_EXPMIN_CURVE102 =
        TNR_gfExpMin[102];
    rTNR_HW.TNR_GF_EXP_CURVE_103.bits.TNR_GF_EXPMIN_CURVE103 =
        TNR_gfExpMin[103];
    rTNR_HW.TNR_GF_EXP_CURVE_104.bits.TNR_GF_EXPMIN_CURVE104 =
        TNR_gfExpMin[104];
    rTNR_HW.TNR_GF_EXP_CURVE_105.bits.TNR_GF_EXPMIN_CURVE105 =
        TNR_gfExpMin[105];
    rTNR_HW.TNR_GF_EXP_CURVE_106.bits.TNR_GF_EXPMIN_CURVE106 =
        TNR_gfExpMin[106];
    rTNR_HW.TNR_GF_EXP_CURVE_107.bits.TNR_GF_EXPMIN_CURVE107 =
        TNR_gfExpMin[107];
    rTNR_HW.TNR_GF_EXP_CURVE_108.bits.TNR_GF_EXPMIN_CURVE108 =
        TNR_gfExpMin[108];
    rTNR_HW.TNR_GF_EXP_CURVE_109.bits.TNR_GF_EXPMIN_CURVE109 =
        TNR_gfExpMin[109];
    rTNR_HW.TNR_GF_EXP_CURVE_110.bits.TNR_GF_EXPMIN_CURVE110 =
        TNR_gfExpMin[110];
    rTNR_HW.TNR_GF_EXP_CURVE_111.bits.TNR_GF_EXPMIN_CURVE111 =
        TNR_gfExpMin[111];
    rTNR_HW.TNR_GF_EXP_CURVE_112.bits.TNR_GF_EXPMIN_CURVE112 =
        TNR_gfExpMin[112];
    rTNR_HW.TNR_GF_EXP_CURVE_113.bits.TNR_GF_EXPMIN_CURVE113 =
        TNR_gfExpMin[113];
    rTNR_HW.TNR_GF_EXP_CURVE_114.bits.TNR_GF_EXPMIN_CURVE114 =
        TNR_gfExpMin[114];
    rTNR_HW.TNR_GF_EXP_CURVE_115.bits.TNR_GF_EXPMIN_CURVE115 =
        TNR_gfExpMin[115];
    rTNR_HW.TNR_GF_EXP_CURVE_116.bits.TNR_GF_EXPMIN_CURVE116 =
        TNR_gfExpMin[116];
    rTNR_HW.TNR_GF_EXP_CURVE_117.bits.TNR_GF_EXPMIN_CURVE117 =
        TNR_gfExpMin[117];
    rTNR_HW.TNR_GF_EXP_CURVE_118.bits.TNR_GF_EXPMIN_CURVE118 =
        TNR_gfExpMin[118];
    rTNR_HW.TNR_GF_EXP_CURVE_119.bits.TNR_GF_EXPMIN_CURVE119 =
        TNR_gfExpMin[119];
    rTNR_HW.TNR_GF_EXP_CURVE_120.bits.TNR_GF_EXPMIN_CURVE120 =
        TNR_gfExpMin[120];
    rTNR_HW.TNR_GF_EXP_CURVE_121.bits.TNR_GF_EXPMIN_CURVE121 =
        TNR_gfExpMin[121];
    rTNR_HW.TNR_GF_EXP_CURVE_122.bits.TNR_GF_EXPMIN_CURVE122 =
        TNR_gfExpMin[122];
    rTNR_HW.TNR_GF_EXP_CURVE_123.bits.TNR_GF_EXPMIN_CURVE123 =
        TNR_gfExpMin[123];
    rTNR_HW.TNR_GF_EXP_CURVE_124.bits.TNR_GF_EXPMIN_CURVE124 =
        TNR_gfExpMin[124];
    rTNR_HW.TNR_GF_EXP_CURVE_125.bits.TNR_GF_EXPMIN_CURVE125 =
        TNR_gfExpMin[125];
    rTNR_HW.TNR_GF_EXP_CURVE_126.bits.TNR_GF_EXPMIN_CURVE126 =
        TNR_gfExpMin[126];
    rTNR_HW.TNR_GF_EXP_CURVE_127.bits.TNR_GF_EXPMIN_CURVE127 =
        TNR_gfExpMin[127];
    rTNR_HW.TNR_GF_EXP_CURVE_128.bits.TNR_GF_EXPMIN_CURVE128 =
        TNR_gfExpMin[128];
    rTNR_HW.TNR_GF_EXP_CURVE_129.bits.TNR_GF_EXPMIN_CURVE129 =
        TNR_gfExpMin[129];
    rTNR_HW.TNR_GF_EXP_CURVE_130.bits.TNR_GF_EXPMIN_CURVE130 =
        TNR_gfExpMin[130];
    rTNR_HW.TNR_GF_EXP_CURVE_131.bits.TNR_GF_EXPMIN_CURVE131 =
        TNR_gfExpMin[131];
    rTNR_HW.TNR_GF_EXP_CURVE_132.bits.TNR_GF_EXPMIN_CURVE132 =
        TNR_gfExpMin[132];
    rTNR_HW.TNR_GF_EXP_CURVE_133.bits.TNR_GF_EXPMIN_CURVE133 =
        TNR_gfExpMin[133];
    rTNR_HW.TNR_GF_EXP_CURVE_134.bits.TNR_GF_EXPMIN_CURVE134 =
        TNR_gfExpMin[134];
    rTNR_HW.TNR_GF_EXP_CURVE_135.bits.TNR_GF_EXPMIN_CURVE135 =
        TNR_gfExpMin[135];
    rTNR_HW.TNR_GF_EXP_CURVE_136.bits.TNR_GF_EXPMIN_CURVE136 =
        TNR_gfExpMin[136];
    rTNR_HW.TNR_GF_EXP_CURVE_137.bits.TNR_GF_EXPMIN_CURVE137 =
        TNR_gfExpMin[137];
    rTNR_HW.TNR_GF_EXP_CURVE_138.bits.TNR_GF_EXPMIN_CURVE138 =
        TNR_gfExpMin[138];
    rTNR_HW.TNR_GF_EXP_CURVE_139.bits.TNR_GF_EXPMIN_CURVE139 =
        TNR_gfExpMin[139];
    rTNR_HW.TNR_GF_EXP_CURVE_140.bits.TNR_GF_EXPMIN_CURVE140 =
        TNR_gfExpMin[140];
    rTNR_HW.TNR_GF_EXP_CURVE_141.bits.TNR_GF_EXPMIN_CURVE141 =
        TNR_gfExpMin[141];
    rTNR_HW.TNR_GF_EXP_CURVE_142.bits.TNR_GF_EXPMIN_CURVE142 =
        TNR_gfExpMin[142];
    rTNR_HW.TNR_GF_EXP_CURVE_143.bits.TNR_GF_EXPMIN_CURVE143 =
        TNR_gfExpMin[143];
    rTNR_HW.TNR_GF_EXP_CURVE_144.bits.TNR_GF_EXPMIN_CURVE144 =
        TNR_gfExpMin[144];
    rTNR_HW.TNR_GF_EXP_CURVE_145.bits.TNR_GF_EXPMIN_CURVE145 =
        TNR_gfExpMin[145];
    rTNR_HW.TNR_GF_EXP_CURVE_146.bits.TNR_GF_EXPMIN_CURVE146 =
        TNR_gfExpMin[146];
    rTNR_HW.TNR_GF_EXP_CURVE_147.bits.TNR_GF_EXPMIN_CURVE147 =
        TNR_gfExpMin[147];
    rTNR_HW.TNR_GF_EXP_CURVE_148.bits.TNR_GF_EXPMIN_CURVE148 =
        TNR_gfExpMin[148];
    rTNR_HW.TNR_GF_EXP_CURVE_149.bits.TNR_GF_EXPMIN_CURVE149 =
        TNR_gfExpMin[149];
    rTNR_HW.TNR_GF_EXP_CURVE_150.bits.TNR_GF_EXPMIN_CURVE150 =
        TNR_gfExpMin[150];
    rTNR_HW.TNR_GF_EXP_CURVE_151.bits.TNR_GF_EXPMIN_CURVE151 =
        TNR_gfExpMin[151];
    rTNR_HW.TNR_GF_EXP_CURVE_152.bits.TNR_GF_EXPMIN_CURVE152 =
        TNR_gfExpMin[152];
    rTNR_HW.TNR_GF_EXP_CURVE_153.bits.TNR_GF_EXPMIN_CURVE153 =
        TNR_gfExpMin[153];
    rTNR_HW.TNR_GF_EXP_CURVE_154.bits.TNR_GF_EXPMIN_CURVE154 =
        TNR_gfExpMin[154];
    rTNR_HW.TNR_GF_EXP_CURVE_155.bits.TNR_GF_EXPMIN_CURVE155 =
        TNR_gfExpMin[155];
    rTNR_HW.TNR_GF_EXP_CURVE_156.bits.TNR_GF_EXPMIN_CURVE156 =
        TNR_gfExpMin[156];
    rTNR_HW.TNR_GF_EXP_CURVE_157.bits.TNR_GF_EXPMIN_CURVE157 =
        TNR_gfExpMin[157];
    rTNR_HW.TNR_GF_EXP_CURVE_158.bits.TNR_GF_EXPMIN_CURVE158 =
        TNR_gfExpMin[158];
    rTNR_HW.TNR_GF_EXP_CURVE_159.bits.TNR_GF_EXPMIN_CURVE159 =
        TNR_gfExpMin[159];
    rTNR_HW.TNR_GF_EXP_CURVE_160.bits.TNR_GF_EXPMIN_CURVE160 =
        TNR_gfExpMin[160];
    rTNR_HW.TNR_GF_EXP_CURVE_161.bits.TNR_GF_EXPMIN_CURVE161 =
        TNR_gfExpMin[161];
    rTNR_HW.TNR_GF_EXP_CURVE_162.bits.TNR_GF_EXPMIN_CURVE162 =
        TNR_gfExpMin[162];
    rTNR_HW.TNR_GF_EXP_CURVE_163.bits.TNR_GF_EXPMIN_CURVE163 =
        TNR_gfExpMin[163];
    rTNR_HW.TNR_GF_EXP_CURVE_164.bits.TNR_GF_EXPMIN_CURVE164 =
        TNR_gfExpMin[164];
    rTNR_HW.TNR_GF_EXP_CURVE_165.bits.TNR_GF_EXPMIN_CURVE165 =
        TNR_gfExpMin[165];
    rTNR_HW.TNR_GF_EXP_CURVE_166.bits.TNR_GF_EXPMIN_CURVE166 =
        TNR_gfExpMin[166];
    rTNR_HW.TNR_GF_EXP_CURVE_167.bits.TNR_GF_EXPMIN_CURVE167 =
        TNR_gfExpMin[167];
    rTNR_HW.TNR_GF_EXP_CURVE_168.bits.TNR_GF_EXPMIN_CURVE168 =
        TNR_gfExpMin[168];
    rTNR_HW.TNR_GF_EXP_CURVE_169.bits.TNR_GF_EXPMIN_CURVE169 =
        TNR_gfExpMin[169];
    rTNR_HW.TNR_GF_EXP_CURVE_170.bits.TNR_GF_EXPMIN_CURVE170 =
        TNR_gfExpMin[170];
    rTNR_HW.TNR_GF_EXP_CURVE_171.bits.TNR_GF_EXPMIN_CURVE171 =
        TNR_gfExpMin[171];
    rTNR_HW.TNR_GF_EXP_CURVE_172.bits.TNR_GF_EXPMIN_CURVE172 =
        TNR_gfExpMin[172];
    rTNR_HW.TNR_GF_EXP_CURVE_173.bits.TNR_GF_EXPMIN_CURVE173 =
        TNR_gfExpMin[173];
    rTNR_HW.TNR_GF_EXP_CURVE_174.bits.TNR_GF_EXPMIN_CURVE174 =
        TNR_gfExpMin[174];
    rTNR_HW.TNR_GF_EXP_CURVE_175.bits.TNR_GF_EXPMIN_CURVE175 =
        TNR_gfExpMin[175];
    rTNR_HW.TNR_GF_EXP_CURVE_176.bits.TNR_GF_EXPMIN_CURVE176 =
        TNR_gfExpMin[176];
    rTNR_HW.TNR_GF_EXP_CURVE_177.bits.TNR_GF_EXPMIN_CURVE177 =
        TNR_gfExpMin[177];
    rTNR_HW.TNR_GF_EXP_CURVE_178.bits.TNR_GF_EXPMIN_CURVE178 =
        TNR_gfExpMin[178];
    rTNR_HW.TNR_GF_EXP_CURVE_179.bits.TNR_GF_EXPMIN_CURVE179 =
        TNR_gfExpMin[179];
    rTNR_HW.TNR_GF_EXP_CURVE_180.bits.TNR_GF_EXPMIN_CURVE180 =
        TNR_gfExpMin[180];
    rTNR_HW.TNR_GF_EXP_CURVE_181.bits.TNR_GF_EXPMIN_CURVE181 =
        TNR_gfExpMin[181];
    rTNR_HW.TNR_GF_EXP_CURVE_182.bits.TNR_GF_EXPMIN_CURVE182 =
        TNR_gfExpMin[182];
    rTNR_HW.TNR_GF_EXP_CURVE_183.bits.TNR_GF_EXPMIN_CURVE183 =
        TNR_gfExpMin[183];
    rTNR_HW.TNR_GF_EXP_CURVE_184.bits.TNR_GF_EXPMIN_CURVE184 =
        TNR_gfExpMin[184];
    rTNR_HW.TNR_GF_EXP_CURVE_185.bits.TNR_GF_EXPMIN_CURVE185 =
        TNR_gfExpMin[185];
    rTNR_HW.TNR_GF_EXP_CURVE_186.bits.TNR_GF_EXPMIN_CURVE186 =
        TNR_gfExpMin[186];
    rTNR_HW.TNR_GF_EXP_CURVE_187.bits.TNR_GF_EXPMIN_CURVE187 =
        TNR_gfExpMin[187];
    rTNR_HW.TNR_GF_EXP_CURVE_188.bits.TNR_GF_EXPMIN_CURVE188 =
        TNR_gfExpMin[188];
    rTNR_HW.TNR_GF_EXP_CURVE_189.bits.TNR_GF_EXPMIN_CURVE189 =
        TNR_gfExpMin[189];
    rTNR_HW.TNR_GF_EXP_CURVE_190.bits.TNR_GF_EXPMIN_CURVE190 =
        TNR_gfExpMin[190];
    rTNR_HW.TNR_GF_EXP_CURVE_191.bits.TNR_GF_EXPMIN_CURVE191 =
        TNR_gfExpMin[191];
    rTNR_HW.TNR_GF_EXP_CURVE_192.bits.TNR_GF_EXPMIN_CURVE192 =
        TNR_gfExpMin[192];
    rTNR_HW.TNR_GF_EXP_CURVE_193.bits.TNR_GF_EXPMIN_CURVE193 =
        TNR_gfExpMin[193];
    rTNR_HW.TNR_GF_EXP_CURVE_194.bits.TNR_GF_EXPMIN_CURVE194 =
        TNR_gfExpMin[194];
    rTNR_HW.TNR_GF_EXP_CURVE_195.bits.TNR_GF_EXPMIN_CURVE195 =
        TNR_gfExpMin[195];
    rTNR_HW.TNR_GF_EXP_CURVE_196.bits.TNR_GF_EXPMIN_CURVE196 =
        TNR_gfExpMin[196];
    rTNR_HW.TNR_GF_EXP_CURVE_197.bits.TNR_GF_EXPMIN_CURVE197 =
        TNR_gfExpMin[197];
    rTNR_HW.TNR_GF_EXP_CURVE_198.bits.TNR_GF_EXPMIN_CURVE198 =
        TNR_gfExpMin[198];
    rTNR_HW.TNR_GF_EXP_CURVE_199.bits.TNR_GF_EXPMIN_CURVE199 =
        TNR_gfExpMin[199];
    rTNR_HW.TNR_GF_EXP_CURVE_200.bits.TNR_GF_EXPMIN_CURVE200 =
        TNR_gfExpMin[200];
    rTNR_HW.TNR_GF_EXP_CURVE_201.bits.TNR_GF_EXPMIN_CURVE201 =
        TNR_gfExpMin[201];
    rTNR_HW.TNR_GF_EXP_CURVE_202.bits.TNR_GF_EXPMIN_CURVE202 =
        TNR_gfExpMin[202];
    rTNR_HW.TNR_GF_EXP_CURVE_203.bits.TNR_GF_EXPMIN_CURVE203 =
        TNR_gfExpMin[203];
    rTNR_HW.TNR_GF_EXP_CURVE_204.bits.TNR_GF_EXPMIN_CURVE204 =
        TNR_gfExpMin[204];
    rTNR_HW.TNR_GF_EXP_CURVE_205.bits.TNR_GF_EXPMIN_CURVE205 =
        TNR_gfExpMin[205];
    rTNR_HW.TNR_GF_EXP_CURVE_206.bits.TNR_GF_EXPMIN_CURVE206 =
        TNR_gfExpMin[206];
    rTNR_HW.TNR_GF_EXP_CURVE_207.bits.TNR_GF_EXPMIN_CURVE207 =
        TNR_gfExpMin[207];
    rTNR_HW.TNR_GF_EXP_CURVE_208.bits.TNR_GF_EXPMIN_CURVE208 =
        TNR_gfExpMin[208];
    rTNR_HW.TNR_GF_EXP_CURVE_209.bits.TNR_GF_EXPMIN_CURVE209 =
        TNR_gfExpMin[209];
    rTNR_HW.TNR_GF_EXP_CURVE_210.bits.TNR_GF_EXPMIN_CURVE210 =
        TNR_gfExpMin[210];
    rTNR_HW.TNR_GF_EXP_CURVE_211.bits.TNR_GF_EXPMIN_CURVE211 =
        TNR_gfExpMin[211];
    rTNR_HW.TNR_GF_EXP_CURVE_212.bits.TNR_GF_EXPMIN_CURVE212 =
        TNR_gfExpMin[212];
    rTNR_HW.TNR_GF_EXP_CURVE_213.bits.TNR_GF_EXPMIN_CURVE213 =
        TNR_gfExpMin[213];
    rTNR_HW.TNR_GF_EXP_CURVE_214.bits.TNR_GF_EXPMIN_CURVE214 =
        TNR_gfExpMin[214];
    rTNR_HW.TNR_GF_EXP_CURVE_215.bits.TNR_GF_EXPMIN_CURVE215 =
        TNR_gfExpMin[215];
    rTNR_HW.TNR_GF_EXP_CURVE_216.bits.TNR_GF_EXPMIN_CURVE216 =
        TNR_gfExpMin[216];
    rTNR_HW.TNR_GF_EXP_CURVE_217.bits.TNR_GF_EXPMIN_CURVE217 =
        TNR_gfExpMin[217];
    rTNR_HW.TNR_GF_EXP_CURVE_218.bits.TNR_GF_EXPMIN_CURVE218 =
        TNR_gfExpMin[218];
    rTNR_HW.TNR_GF_EXP_CURVE_219.bits.TNR_GF_EXPMIN_CURVE219 =
        TNR_gfExpMin[219];
    rTNR_HW.TNR_GF_EXP_CURVE_220.bits.TNR_GF_EXPMIN_CURVE220 =
        TNR_gfExpMin[220];
    rTNR_HW.TNR_GF_EXP_CURVE_221.bits.TNR_GF_EXPMIN_CURVE221 =
        TNR_gfExpMin[221];
    rTNR_HW.TNR_GF_EXP_CURVE_222.bits.TNR_GF_EXPMIN_CURVE222 =
        TNR_gfExpMin[222];
    rTNR_HW.TNR_GF_EXP_CURVE_223.bits.TNR_GF_EXPMIN_CURVE223 =
        TNR_gfExpMin[223];
    rTNR_HW.TNR_GF_EXP_CURVE_224.bits.TNR_GF_EXPMIN_CURVE224 =
        TNR_gfExpMin[224];
    rTNR_HW.TNR_GF_EXP_CURVE_225.bits.TNR_GF_EXPMIN_CURVE225 =
        TNR_gfExpMin[225];
    rTNR_HW.TNR_GF_EXP_CURVE_226.bits.TNR_GF_EXPMIN_CURVE226 =
        TNR_gfExpMin[226];
    rTNR_HW.TNR_GF_EXP_CURVE_227.bits.TNR_GF_EXPMIN_CURVE227 =
        TNR_gfExpMin[227];
    rTNR_HW.TNR_GF_EXP_CURVE_228.bits.TNR_GF_EXPMIN_CURVE228 =
        TNR_gfExpMin[228];
    rTNR_HW.TNR_GF_EXP_CURVE_229.bits.TNR_GF_EXPMIN_CURVE229 =
        TNR_gfExpMin[229];
    rTNR_HW.TNR_GF_EXP_CURVE_230.bits.TNR_GF_EXPMIN_CURVE230 =
        TNR_gfExpMin[230];
    rTNR_HW.TNR_GF_EXP_CURVE_231.bits.TNR_GF_EXPMIN_CURVE231 =
        TNR_gfExpMin[231];
    rTNR_HW.TNR_GF_EXP_CURVE_232.bits.TNR_GF_EXPMIN_CURVE232 =
        TNR_gfExpMin[232];
    rTNR_HW.TNR_GF_EXP_CURVE_233.bits.TNR_GF_EXPMIN_CURVE233 =
        TNR_gfExpMin[233];
    rTNR_HW.TNR_GF_EXP_CURVE_234.bits.TNR_GF_EXPMIN_CURVE234 =
        TNR_gfExpMin[234];
    rTNR_HW.TNR_GF_EXP_CURVE_235.bits.TNR_GF_EXPMIN_CURVE235 =
        TNR_gfExpMin[235];
    rTNR_HW.TNR_GF_EXP_CURVE_236.bits.TNR_GF_EXPMIN_CURVE236 =
        TNR_gfExpMin[236];
    rTNR_HW.TNR_GF_EXP_CURVE_237.bits.TNR_GF_EXPMIN_CURVE237 =
        TNR_gfExpMin[237];
    rTNR_HW.TNR_GF_EXP_CURVE_238.bits.TNR_GF_EXPMIN_CURVE238 =
        TNR_gfExpMin[238];
    rTNR_HW.TNR_GF_EXP_CURVE_239.bits.TNR_GF_EXPMIN_CURVE239 =
        TNR_gfExpMin[239];
    rTNR_HW.TNR_GF_EXP_CURVE_240.bits.TNR_GF_EXPMIN_CURVE240 =
        TNR_gfExpMin[240];
    rTNR_HW.TNR_GF_EXP_CURVE_241.bits.TNR_GF_EXPMIN_CURVE241 =
        TNR_gfExpMin[241];
    rTNR_HW.TNR_GF_EXP_CURVE_242.bits.TNR_GF_EXPMIN_CURVE242 =
        TNR_gfExpMin[242];
    rTNR_HW.TNR_GF_EXP_CURVE_243.bits.TNR_GF_EXPMIN_CURVE243 =
        TNR_gfExpMin[243];
    rTNR_HW.TNR_GF_EXP_CURVE_244.bits.TNR_GF_EXPMIN_CURVE244 =
        TNR_gfExpMin[244];
    rTNR_HW.TNR_GF_EXP_CURVE_245.bits.TNR_GF_EXPMIN_CURVE245 =
        TNR_gfExpMin[245];
    rTNR_HW.TNR_GF_EXP_CURVE_246.bits.TNR_GF_EXPMIN_CURVE246 =
        TNR_gfExpMin[246];
    rTNR_HW.TNR_GF_EXP_CURVE_247.bits.TNR_GF_EXPMIN_CURVE247 =
        TNR_gfExpMin[247];
    rTNR_HW.TNR_GF_EXP_CURVE_248.bits.TNR_GF_EXPMIN_CURVE248 =
        TNR_gfExpMin[248];
    rTNR_HW.TNR_GF_EXP_CURVE_249.bits.TNR_GF_EXPMIN_CURVE249 =
        TNR_gfExpMin[249];
    rTNR_HW.TNR_GF_EXP_CURVE_250.bits.TNR_GF_EXPMIN_CURVE250 =
        TNR_gfExpMin[250];
    rTNR_HW.TNR_GF_EXP_CURVE_251.bits.TNR_GF_EXPMIN_CURVE251 =
        TNR_gfExpMin[251];
    rTNR_HW.TNR_GF_EXP_CURVE_252.bits.TNR_GF_EXPMIN_CURVE252 =
        TNR_gfExpMin[252];
    rTNR_HW.TNR_GF_EXP_CURVE_253.bits.TNR_GF_EXPMIN_CURVE253 =
        TNR_gfExpMin[253];
    rTNR_HW.TNR_GF_EXP_CURVE_254.bits.TNR_GF_EXPMIN_CURVE254 =
        TNR_gfExpMin[254];
    rTNR_HW.TNR_GF_EXP_CURVE_255.bits.TNR_GF_EXPMIN_CURVE255 =
        TNR_gfExpMin[255];
  }
  // TNR_GFMinCurve
  {
    rTNR_HW.TNR_GF_EXP_CURVE_0.bits.TNR_GF_EXPMAX_CURVE0 = TNR_gfExpMax[0];
    rTNR_HW.TNR_GF_EXP_CURVE_1.bits.TNR_GF_EXPMAX_CURVE1 = TNR_gfExpMax[1];
    rTNR_HW.TNR_GF_EXP_CURVE_2.bits.TNR_GF_EXPMAX_CURVE2 = TNR_gfExpMax[2];
    rTNR_HW.TNR_GF_EXP_CURVE_3.bits.TNR_GF_EXPMAX_CURVE3 = TNR_gfExpMax[3];
    rTNR_HW.TNR_GF_EXP_CURVE_4.bits.TNR_GF_EXPMAX_CURVE4 = TNR_gfExpMax[4];
    rTNR_HW.TNR_GF_EXP_CURVE_5.bits.TNR_GF_EXPMAX_CURVE5 = TNR_gfExpMax[5];
    rTNR_HW.TNR_GF_EXP_CURVE_6.bits.TNR_GF_EXPMAX_CURVE6 = TNR_gfExpMax[6];
    rTNR_HW.TNR_GF_EXP_CURVE_7.bits.TNR_GF_EXPMAX_CURVE7 = TNR_gfExpMax[7];
    rTNR_HW.TNR_GF_EXP_CURVE_8.bits.TNR_GF_EXPMAX_CURVE8 = TNR_gfExpMax[8];
    rTNR_HW.TNR_GF_EXP_CURVE_9.bits.TNR_GF_EXPMAX_CURVE9 = TNR_gfExpMax[9];
    rTNR_HW.TNR_GF_EXP_CURVE_10.bits.TNR_GF_EXPMAX_CURVE10 = TNR_gfExpMax[10];
    rTNR_HW.TNR_GF_EXP_CURVE_11.bits.TNR_GF_EXPMAX_CURVE11 = TNR_gfExpMax[11];
    rTNR_HW.TNR_GF_EXP_CURVE_12.bits.TNR_GF_EXPMAX_CURVE12 = TNR_gfExpMax[12];
    rTNR_HW.TNR_GF_EXP_CURVE_13.bits.TNR_GF_EXPMAX_CURVE13 = TNR_gfExpMax[13];
    rTNR_HW.TNR_GF_EXP_CURVE_14.bits.TNR_GF_EXPMAX_CURVE14 = TNR_gfExpMax[14];
    rTNR_HW.TNR_GF_EXP_CURVE_15.bits.TNR_GF_EXPMAX_CURVE15 = TNR_gfExpMax[15];
    rTNR_HW.TNR_GF_EXP_CURVE_16.bits.TNR_GF_EXPMAX_CURVE16 = TNR_gfExpMax[16];
    rTNR_HW.TNR_GF_EXP_CURVE_17.bits.TNR_GF_EXPMAX_CURVE17 = TNR_gfExpMax[17];
    rTNR_HW.TNR_GF_EXP_CURVE_18.bits.TNR_GF_EXPMAX_CURVE18 = TNR_gfExpMax[18];
    rTNR_HW.TNR_GF_EXP_CURVE_19.bits.TNR_GF_EXPMAX_CURVE19 = TNR_gfExpMax[19];
    rTNR_HW.TNR_GF_EXP_CURVE_20.bits.TNR_GF_EXPMAX_CURVE20 = TNR_gfExpMax[20];
    rTNR_HW.TNR_GF_EXP_CURVE_21.bits.TNR_GF_EXPMAX_CURVE21 = TNR_gfExpMax[21];
    rTNR_HW.TNR_GF_EXP_CURVE_22.bits.TNR_GF_EXPMAX_CURVE22 = TNR_gfExpMax[22];
    rTNR_HW.TNR_GF_EXP_CURVE_23.bits.TNR_GF_EXPMAX_CURVE23 = TNR_gfExpMax[23];
    rTNR_HW.TNR_GF_EXP_CURVE_24.bits.TNR_GF_EXPMAX_CURVE24 = TNR_gfExpMax[24];
    rTNR_HW.TNR_GF_EXP_CURVE_25.bits.TNR_GF_EXPMAX_CURVE25 = TNR_gfExpMax[25];
    rTNR_HW.TNR_GF_EXP_CURVE_26.bits.TNR_GF_EXPMAX_CURVE26 = TNR_gfExpMax[26];
    rTNR_HW.TNR_GF_EXP_CURVE_27.bits.TNR_GF_EXPMAX_CURVE27 = TNR_gfExpMax[27];
    rTNR_HW.TNR_GF_EXP_CURVE_28.bits.TNR_GF_EXPMAX_CURVE28 = TNR_gfExpMax[28];
    rTNR_HW.TNR_GF_EXP_CURVE_29.bits.TNR_GF_EXPMAX_CURVE29 = TNR_gfExpMax[29];
    rTNR_HW.TNR_GF_EXP_CURVE_30.bits.TNR_GF_EXPMAX_CURVE30 = TNR_gfExpMax[30];
    rTNR_HW.TNR_GF_EXP_CURVE_31.bits.TNR_GF_EXPMAX_CURVE31 = TNR_gfExpMax[31];
    rTNR_HW.TNR_GF_EXP_CURVE_32.bits.TNR_GF_EXPMAX_CURVE32 = TNR_gfExpMax[32];
    rTNR_HW.TNR_GF_EXP_CURVE_33.bits.TNR_GF_EXPMAX_CURVE33 = TNR_gfExpMax[33];
    rTNR_HW.TNR_GF_EXP_CURVE_34.bits.TNR_GF_EXPMAX_CURVE34 = TNR_gfExpMax[34];
    rTNR_HW.TNR_GF_EXP_CURVE_35.bits.TNR_GF_EXPMAX_CURVE35 = TNR_gfExpMax[35];
    rTNR_HW.TNR_GF_EXP_CURVE_36.bits.TNR_GF_EXPMAX_CURVE36 = TNR_gfExpMax[36];
    rTNR_HW.TNR_GF_EXP_CURVE_37.bits.TNR_GF_EXPMAX_CURVE37 = TNR_gfExpMax[37];
    rTNR_HW.TNR_GF_EXP_CURVE_38.bits.TNR_GF_EXPMAX_CURVE38 = TNR_gfExpMax[38];
    rTNR_HW.TNR_GF_EXP_CURVE_39.bits.TNR_GF_EXPMAX_CURVE39 = TNR_gfExpMax[39];
    rTNR_HW.TNR_GF_EXP_CURVE_40.bits.TNR_GF_EXPMAX_CURVE40 = TNR_gfExpMax[40];
    rTNR_HW.TNR_GF_EXP_CURVE_41.bits.TNR_GF_EXPMAX_CURVE41 = TNR_gfExpMax[41];
    rTNR_HW.TNR_GF_EXP_CURVE_42.bits.TNR_GF_EXPMAX_CURVE42 = TNR_gfExpMax[42];
    rTNR_HW.TNR_GF_EXP_CURVE_43.bits.TNR_GF_EXPMAX_CURVE43 = TNR_gfExpMax[43];
    rTNR_HW.TNR_GF_EXP_CURVE_44.bits.TNR_GF_EXPMAX_CURVE44 = TNR_gfExpMax[44];
    rTNR_HW.TNR_GF_EXP_CURVE_45.bits.TNR_GF_EXPMAX_CURVE45 = TNR_gfExpMax[45];
    rTNR_HW.TNR_GF_EXP_CURVE_46.bits.TNR_GF_EXPMAX_CURVE46 = TNR_gfExpMax[46];
    rTNR_HW.TNR_GF_EXP_CURVE_47.bits.TNR_GF_EXPMAX_CURVE47 = TNR_gfExpMax[47];
    rTNR_HW.TNR_GF_EXP_CURVE_48.bits.TNR_GF_EXPMAX_CURVE48 = TNR_gfExpMax[48];
    rTNR_HW.TNR_GF_EXP_CURVE_49.bits.TNR_GF_EXPMAX_CURVE49 = TNR_gfExpMax[49];
    rTNR_HW.TNR_GF_EXP_CURVE_50.bits.TNR_GF_EXPMAX_CURVE50 = TNR_gfExpMax[50];
    rTNR_HW.TNR_GF_EXP_CURVE_51.bits.TNR_GF_EXPMAX_CURVE51 = TNR_gfExpMax[51];
    rTNR_HW.TNR_GF_EXP_CURVE_52.bits.TNR_GF_EXPMAX_CURVE52 = TNR_gfExpMax[52];
    rTNR_HW.TNR_GF_EXP_CURVE_53.bits.TNR_GF_EXPMAX_CURVE53 = TNR_gfExpMax[53];
    rTNR_HW.TNR_GF_EXP_CURVE_54.bits.TNR_GF_EXPMAX_CURVE54 = TNR_gfExpMax[54];
    rTNR_HW.TNR_GF_EXP_CURVE_55.bits.TNR_GF_EXPMAX_CURVE55 = TNR_gfExpMax[55];
    rTNR_HW.TNR_GF_EXP_CURVE_56.bits.TNR_GF_EXPMAX_CURVE56 = TNR_gfExpMax[56];
    rTNR_HW.TNR_GF_EXP_CURVE_57.bits.TNR_GF_EXPMAX_CURVE57 = TNR_gfExpMax[57];
    rTNR_HW.TNR_GF_EXP_CURVE_58.bits.TNR_GF_EXPMAX_CURVE58 = TNR_gfExpMax[58];
    rTNR_HW.TNR_GF_EXP_CURVE_59.bits.TNR_GF_EXPMAX_CURVE59 = TNR_gfExpMax[59];
    rTNR_HW.TNR_GF_EXP_CURVE_60.bits.TNR_GF_EXPMAX_CURVE60 = TNR_gfExpMax[60];
    rTNR_HW.TNR_GF_EXP_CURVE_61.bits.TNR_GF_EXPMAX_CURVE61 = TNR_gfExpMax[61];
    rTNR_HW.TNR_GF_EXP_CURVE_62.bits.TNR_GF_EXPMAX_CURVE62 = TNR_gfExpMax[62];
    rTNR_HW.TNR_GF_EXP_CURVE_63.bits.TNR_GF_EXPMAX_CURVE63 = TNR_gfExpMax[63];
    rTNR_HW.TNR_GF_EXP_CURVE_64.bits.TNR_GF_EXPMAX_CURVE64 = TNR_gfExpMax[64];
    rTNR_HW.TNR_GF_EXP_CURVE_65.bits.TNR_GF_EXPMAX_CURVE65 = TNR_gfExpMax[65];
    rTNR_HW.TNR_GF_EXP_CURVE_66.bits.TNR_GF_EXPMAX_CURVE66 = TNR_gfExpMax[66];
    rTNR_HW.TNR_GF_EXP_CURVE_67.bits.TNR_GF_EXPMAX_CURVE67 = TNR_gfExpMax[67];
    rTNR_HW.TNR_GF_EXP_CURVE_68.bits.TNR_GF_EXPMAX_CURVE68 = TNR_gfExpMax[68];
    rTNR_HW.TNR_GF_EXP_CURVE_69.bits.TNR_GF_EXPMAX_CURVE69 = TNR_gfExpMax[69];
    rTNR_HW.TNR_GF_EXP_CURVE_70.bits.TNR_GF_EXPMAX_CURVE70 = TNR_gfExpMax[70];
    rTNR_HW.TNR_GF_EXP_CURVE_71.bits.TNR_GF_EXPMAX_CURVE71 = TNR_gfExpMax[71];
    rTNR_HW.TNR_GF_EXP_CURVE_72.bits.TNR_GF_EXPMAX_CURVE72 = TNR_gfExpMax[72];
    rTNR_HW.TNR_GF_EXP_CURVE_73.bits.TNR_GF_EXPMAX_CURVE73 = TNR_gfExpMax[73];
    rTNR_HW.TNR_GF_EXP_CURVE_74.bits.TNR_GF_EXPMAX_CURVE74 = TNR_gfExpMax[74];
    rTNR_HW.TNR_GF_EXP_CURVE_75.bits.TNR_GF_EXPMAX_CURVE75 = TNR_gfExpMax[75];
    rTNR_HW.TNR_GF_EXP_CURVE_76.bits.TNR_GF_EXPMAX_CURVE76 = TNR_gfExpMax[76];
    rTNR_HW.TNR_GF_EXP_CURVE_77.bits.TNR_GF_EXPMAX_CURVE77 = TNR_gfExpMax[77];
    rTNR_HW.TNR_GF_EXP_CURVE_78.bits.TNR_GF_EXPMAX_CURVE78 = TNR_gfExpMax[78];
    rTNR_HW.TNR_GF_EXP_CURVE_79.bits.TNR_GF_EXPMAX_CURVE79 = TNR_gfExpMax[79];
    rTNR_HW.TNR_GF_EXP_CURVE_80.bits.TNR_GF_EXPMAX_CURVE80 = TNR_gfExpMax[80];
    rTNR_HW.TNR_GF_EXP_CURVE_81.bits.TNR_GF_EXPMAX_CURVE81 = TNR_gfExpMax[81];
    rTNR_HW.TNR_GF_EXP_CURVE_82.bits.TNR_GF_EXPMAX_CURVE82 = TNR_gfExpMax[82];
    rTNR_HW.TNR_GF_EXP_CURVE_83.bits.TNR_GF_EXPMAX_CURVE83 = TNR_gfExpMax[83];
    rTNR_HW.TNR_GF_EXP_CURVE_84.bits.TNR_GF_EXPMAX_CURVE84 = TNR_gfExpMax[84];
    rTNR_HW.TNR_GF_EXP_CURVE_85.bits.TNR_GF_EXPMAX_CURVE85 = TNR_gfExpMax[85];
    rTNR_HW.TNR_GF_EXP_CURVE_86.bits.TNR_GF_EXPMAX_CURVE86 = TNR_gfExpMax[86];
    rTNR_HW.TNR_GF_EXP_CURVE_87.bits.TNR_GF_EXPMAX_CURVE87 = TNR_gfExpMax[87];
    rTNR_HW.TNR_GF_EXP_CURVE_88.bits.TNR_GF_EXPMAX_CURVE88 = TNR_gfExpMax[88];
    rTNR_HW.TNR_GF_EXP_CURVE_89.bits.TNR_GF_EXPMAX_CURVE89 = TNR_gfExpMax[89];
    rTNR_HW.TNR_GF_EXP_CURVE_90.bits.TNR_GF_EXPMAX_CURVE90 = TNR_gfExpMax[90];
    rTNR_HW.TNR_GF_EXP_CURVE_91.bits.TNR_GF_EXPMAX_CURVE91 = TNR_gfExpMax[91];
    rTNR_HW.TNR_GF_EXP_CURVE_92.bits.TNR_GF_EXPMAX_CURVE92 = TNR_gfExpMax[92];
    rTNR_HW.TNR_GF_EXP_CURVE_93.bits.TNR_GF_EXPMAX_CURVE93 = TNR_gfExpMax[93];
    rTNR_HW.TNR_GF_EXP_CURVE_94.bits.TNR_GF_EXPMAX_CURVE94 = TNR_gfExpMax[94];
    rTNR_HW.TNR_GF_EXP_CURVE_95.bits.TNR_GF_EXPMAX_CURVE95 = TNR_gfExpMax[95];
    rTNR_HW.TNR_GF_EXP_CURVE_96.bits.TNR_GF_EXPMAX_CURVE96 = TNR_gfExpMax[96];
    rTNR_HW.TNR_GF_EXP_CURVE_97.bits.TNR_GF_EXPMAX_CURVE97 = TNR_gfExpMax[97];
    rTNR_HW.TNR_GF_EXP_CURVE_98.bits.TNR_GF_EXPMAX_CURVE98 = TNR_gfExpMax[98];
    rTNR_HW.TNR_GF_EXP_CURVE_99.bits.TNR_GF_EXPMAX_CURVE99 = TNR_gfExpMax[99];
    rTNR_HW.TNR_GF_EXP_CURVE_100.bits.TNR_GF_EXPMAX_CURVE100 =
        TNR_gfExpMax[100];
    rTNR_HW.TNR_GF_EXP_CURVE_101.bits.TNR_GF_EXPMAX_CURVE101 =
        TNR_gfExpMax[101];
    rTNR_HW.TNR_GF_EXP_CURVE_102.bits.TNR_GF_EXPMAX_CURVE102 =
        TNR_gfExpMax[102];
    rTNR_HW.TNR_GF_EXP_CURVE_103.bits.TNR_GF_EXPMAX_CURVE103 =
        TNR_gfExpMax[103];
    rTNR_HW.TNR_GF_EXP_CURVE_104.bits.TNR_GF_EXPMAX_CURVE104 =
        TNR_gfExpMax[104];
    rTNR_HW.TNR_GF_EXP_CURVE_105.bits.TNR_GF_EXPMAX_CURVE105 =
        TNR_gfExpMax[105];
    rTNR_HW.TNR_GF_EXP_CURVE_106.bits.TNR_GF_EXPMAX_CURVE106 =
        TNR_gfExpMax[106];
    rTNR_HW.TNR_GF_EXP_CURVE_107.bits.TNR_GF_EXPMAX_CURVE107 =
        TNR_gfExpMax[107];
    rTNR_HW.TNR_GF_EXP_CURVE_108.bits.TNR_GF_EXPMAX_CURVE108 =
        TNR_gfExpMax[108];
    rTNR_HW.TNR_GF_EXP_CURVE_109.bits.TNR_GF_EXPMAX_CURVE109 =
        TNR_gfExpMax[109];
    rTNR_HW.TNR_GF_EXP_CURVE_110.bits.TNR_GF_EXPMAX_CURVE110 =
        TNR_gfExpMax[110];
    rTNR_HW.TNR_GF_EXP_CURVE_111.bits.TNR_GF_EXPMAX_CURVE111 =
        TNR_gfExpMax[111];
    rTNR_HW.TNR_GF_EXP_CURVE_112.bits.TNR_GF_EXPMAX_CURVE112 =
        TNR_gfExpMax[112];
    rTNR_HW.TNR_GF_EXP_CURVE_113.bits.TNR_GF_EXPMAX_CURVE113 =
        TNR_gfExpMax[113];
    rTNR_HW.TNR_GF_EXP_CURVE_114.bits.TNR_GF_EXPMAX_CURVE114 =
        TNR_gfExpMax[114];
    rTNR_HW.TNR_GF_EXP_CURVE_115.bits.TNR_GF_EXPMAX_CURVE115 =
        TNR_gfExpMax[115];
    rTNR_HW.TNR_GF_EXP_CURVE_116.bits.TNR_GF_EXPMAX_CURVE116 =
        TNR_gfExpMax[116];
    rTNR_HW.TNR_GF_EXP_CURVE_117.bits.TNR_GF_EXPMAX_CURVE117 =
        TNR_gfExpMax[117];
    rTNR_HW.TNR_GF_EXP_CURVE_118.bits.TNR_GF_EXPMAX_CURVE118 =
        TNR_gfExpMax[118];
    rTNR_HW.TNR_GF_EXP_CURVE_119.bits.TNR_GF_EXPMAX_CURVE119 =
        TNR_gfExpMax[119];
    rTNR_HW.TNR_GF_EXP_CURVE_120.bits.TNR_GF_EXPMAX_CURVE120 =
        TNR_gfExpMax[120];
    rTNR_HW.TNR_GF_EXP_CURVE_121.bits.TNR_GF_EXPMAX_CURVE121 =
        TNR_gfExpMax[121];
    rTNR_HW.TNR_GF_EXP_CURVE_122.bits.TNR_GF_EXPMAX_CURVE122 =
        TNR_gfExpMax[122];
    rTNR_HW.TNR_GF_EXP_CURVE_123.bits.TNR_GF_EXPMAX_CURVE123 =
        TNR_gfExpMax[123];
    rTNR_HW.TNR_GF_EXP_CURVE_124.bits.TNR_GF_EXPMAX_CURVE124 =
        TNR_gfExpMax[124];
    rTNR_HW.TNR_GF_EXP_CURVE_125.bits.TNR_GF_EXPMAX_CURVE125 =
        TNR_gfExpMax[125];
    rTNR_HW.TNR_GF_EXP_CURVE_126.bits.TNR_GF_EXPMAX_CURVE126 =
        TNR_gfExpMax[126];
    rTNR_HW.TNR_GF_EXP_CURVE_127.bits.TNR_GF_EXPMAX_CURVE127 =
        TNR_gfExpMax[127];
    rTNR_HW.TNR_GF_EXP_CURVE_128.bits.TNR_GF_EXPMAX_CURVE128 =
        TNR_gfExpMax[128];
    rTNR_HW.TNR_GF_EXP_CURVE_129.bits.TNR_GF_EXPMAX_CURVE129 =
        TNR_gfExpMax[129];
    rTNR_HW.TNR_GF_EXP_CURVE_130.bits.TNR_GF_EXPMAX_CURVE130 =
        TNR_gfExpMax[130];
    rTNR_HW.TNR_GF_EXP_CURVE_131.bits.TNR_GF_EXPMAX_CURVE131 =
        TNR_gfExpMax[131];
    rTNR_HW.TNR_GF_EXP_CURVE_132.bits.TNR_GF_EXPMAX_CURVE132 =
        TNR_gfExpMax[132];
    rTNR_HW.TNR_GF_EXP_CURVE_133.bits.TNR_GF_EXPMAX_CURVE133 =
        TNR_gfExpMax[133];
    rTNR_HW.TNR_GF_EXP_CURVE_134.bits.TNR_GF_EXPMAX_CURVE134 =
        TNR_gfExpMax[134];
    rTNR_HW.TNR_GF_EXP_CURVE_135.bits.TNR_GF_EXPMAX_CURVE135 =
        TNR_gfExpMax[135];
    rTNR_HW.TNR_GF_EXP_CURVE_136.bits.TNR_GF_EXPMAX_CURVE136 =
        TNR_gfExpMax[136];
    rTNR_HW.TNR_GF_EXP_CURVE_137.bits.TNR_GF_EXPMAX_CURVE137 =
        TNR_gfExpMax[137];
    rTNR_HW.TNR_GF_EXP_CURVE_138.bits.TNR_GF_EXPMAX_CURVE138 =
        TNR_gfExpMax[138];
    rTNR_HW.TNR_GF_EXP_CURVE_139.bits.TNR_GF_EXPMAX_CURVE139 =
        TNR_gfExpMax[139];
    rTNR_HW.TNR_GF_EXP_CURVE_140.bits.TNR_GF_EXPMAX_CURVE140 =
        TNR_gfExpMax[140];
    rTNR_HW.TNR_GF_EXP_CURVE_141.bits.TNR_GF_EXPMAX_CURVE141 =
        TNR_gfExpMax[141];
    rTNR_HW.TNR_GF_EXP_CURVE_142.bits.TNR_GF_EXPMAX_CURVE142 =
        TNR_gfExpMax[142];
    rTNR_HW.TNR_GF_EXP_CURVE_143.bits.TNR_GF_EXPMAX_CURVE143 =
        TNR_gfExpMax[143];
    rTNR_HW.TNR_GF_EXP_CURVE_144.bits.TNR_GF_EXPMAX_CURVE144 =
        TNR_gfExpMax[144];
    rTNR_HW.TNR_GF_EXP_CURVE_145.bits.TNR_GF_EXPMAX_CURVE145 =
        TNR_gfExpMax[145];
    rTNR_HW.TNR_GF_EXP_CURVE_146.bits.TNR_GF_EXPMAX_CURVE146 =
        TNR_gfExpMax[146];
    rTNR_HW.TNR_GF_EXP_CURVE_147.bits.TNR_GF_EXPMAX_CURVE147 =
        TNR_gfExpMax[147];
    rTNR_HW.TNR_GF_EXP_CURVE_148.bits.TNR_GF_EXPMAX_CURVE148 =
        TNR_gfExpMax[148];
    rTNR_HW.TNR_GF_EXP_CURVE_149.bits.TNR_GF_EXPMAX_CURVE149 =
        TNR_gfExpMax[149];
    rTNR_HW.TNR_GF_EXP_CURVE_150.bits.TNR_GF_EXPMAX_CURVE150 =
        TNR_gfExpMax[150];
    rTNR_HW.TNR_GF_EXP_CURVE_151.bits.TNR_GF_EXPMAX_CURVE151 =
        TNR_gfExpMax[151];
    rTNR_HW.TNR_GF_EXP_CURVE_152.bits.TNR_GF_EXPMAX_CURVE152 =
        TNR_gfExpMax[152];
    rTNR_HW.TNR_GF_EXP_CURVE_153.bits.TNR_GF_EXPMAX_CURVE153 =
        TNR_gfExpMax[153];
    rTNR_HW.TNR_GF_EXP_CURVE_154.bits.TNR_GF_EXPMAX_CURVE154 =
        TNR_gfExpMax[154];
    rTNR_HW.TNR_GF_EXP_CURVE_155.bits.TNR_GF_EXPMAX_CURVE155 =
        TNR_gfExpMax[155];
    rTNR_HW.TNR_GF_EXP_CURVE_156.bits.TNR_GF_EXPMAX_CURVE156 =
        TNR_gfExpMax[156];
    rTNR_HW.TNR_GF_EXP_CURVE_157.bits.TNR_GF_EXPMAX_CURVE157 =
        TNR_gfExpMax[157];
    rTNR_HW.TNR_GF_EXP_CURVE_158.bits.TNR_GF_EXPMAX_CURVE158 =
        TNR_gfExpMax[158];
    rTNR_HW.TNR_GF_EXP_CURVE_159.bits.TNR_GF_EXPMAX_CURVE159 =
        TNR_gfExpMax[159];
    rTNR_HW.TNR_GF_EXP_CURVE_160.bits.TNR_GF_EXPMAX_CURVE160 =
        TNR_gfExpMax[160];
    rTNR_HW.TNR_GF_EXP_CURVE_161.bits.TNR_GF_EXPMAX_CURVE161 =
        TNR_gfExpMax[161];
    rTNR_HW.TNR_GF_EXP_CURVE_162.bits.TNR_GF_EXPMAX_CURVE162 =
        TNR_gfExpMax[162];
    rTNR_HW.TNR_GF_EXP_CURVE_163.bits.TNR_GF_EXPMAX_CURVE163 =
        TNR_gfExpMax[163];
    rTNR_HW.TNR_GF_EXP_CURVE_164.bits.TNR_GF_EXPMAX_CURVE164 =
        TNR_gfExpMax[164];
    rTNR_HW.TNR_GF_EXP_CURVE_165.bits.TNR_GF_EXPMAX_CURVE165 =
        TNR_gfExpMax[165];
    rTNR_HW.TNR_GF_EXP_CURVE_166.bits.TNR_GF_EXPMAX_CURVE166 =
        TNR_gfExpMax[166];
    rTNR_HW.TNR_GF_EXP_CURVE_167.bits.TNR_GF_EXPMAX_CURVE167 =
        TNR_gfExpMax[167];
    rTNR_HW.TNR_GF_EXP_CURVE_168.bits.TNR_GF_EXPMAX_CURVE168 =
        TNR_gfExpMax[168];
    rTNR_HW.TNR_GF_EXP_CURVE_169.bits.TNR_GF_EXPMAX_CURVE169 =
        TNR_gfExpMax[169];
    rTNR_HW.TNR_GF_EXP_CURVE_170.bits.TNR_GF_EXPMAX_CURVE170 =
        TNR_gfExpMax[170];
    rTNR_HW.TNR_GF_EXP_CURVE_171.bits.TNR_GF_EXPMAX_CURVE171 =
        TNR_gfExpMax[171];
    rTNR_HW.TNR_GF_EXP_CURVE_172.bits.TNR_GF_EXPMAX_CURVE172 =
        TNR_gfExpMax[172];
    rTNR_HW.TNR_GF_EXP_CURVE_173.bits.TNR_GF_EXPMAX_CURVE173 =
        TNR_gfExpMax[173];
    rTNR_HW.TNR_GF_EXP_CURVE_174.bits.TNR_GF_EXPMAX_CURVE174 =
        TNR_gfExpMax[174];
    rTNR_HW.TNR_GF_EXP_CURVE_175.bits.TNR_GF_EXPMAX_CURVE175 =
        TNR_gfExpMax[175];
    rTNR_HW.TNR_GF_EXP_CURVE_176.bits.TNR_GF_EXPMAX_CURVE176 =
        TNR_gfExpMax[176];
    rTNR_HW.TNR_GF_EXP_CURVE_177.bits.TNR_GF_EXPMAX_CURVE177 =
        TNR_gfExpMax[177];
    rTNR_HW.TNR_GF_EXP_CURVE_178.bits.TNR_GF_EXPMAX_CURVE178 =
        TNR_gfExpMax[178];
    rTNR_HW.TNR_GF_EXP_CURVE_179.bits.TNR_GF_EXPMAX_CURVE179 =
        TNR_gfExpMax[179];
    rTNR_HW.TNR_GF_EXP_CURVE_180.bits.TNR_GF_EXPMAX_CURVE180 =
        TNR_gfExpMax[180];
    rTNR_HW.TNR_GF_EXP_CURVE_181.bits.TNR_GF_EXPMAX_CURVE181 =
        TNR_gfExpMax[181];
    rTNR_HW.TNR_GF_EXP_CURVE_182.bits.TNR_GF_EXPMAX_CURVE182 =
        TNR_gfExpMax[182];
    rTNR_HW.TNR_GF_EXP_CURVE_183.bits.TNR_GF_EXPMAX_CURVE183 =
        TNR_gfExpMax[183];
    rTNR_HW.TNR_GF_EXP_CURVE_184.bits.TNR_GF_EXPMAX_CURVE184 =
        TNR_gfExpMax[184];
    rTNR_HW.TNR_GF_EXP_CURVE_185.bits.TNR_GF_EXPMAX_CURVE185 =
        TNR_gfExpMax[185];
    rTNR_HW.TNR_GF_EXP_CURVE_186.bits.TNR_GF_EXPMAX_CURVE186 =
        TNR_gfExpMax[186];
    rTNR_HW.TNR_GF_EXP_CURVE_187.bits.TNR_GF_EXPMAX_CURVE187 =
        TNR_gfExpMax[187];
    rTNR_HW.TNR_GF_EXP_CURVE_188.bits.TNR_GF_EXPMAX_CURVE188 =
        TNR_gfExpMax[188];
    rTNR_HW.TNR_GF_EXP_CURVE_189.bits.TNR_GF_EXPMAX_CURVE189 =
        TNR_gfExpMax[189];
    rTNR_HW.TNR_GF_EXP_CURVE_190.bits.TNR_GF_EXPMAX_CURVE190 =
        TNR_gfExpMax[190];
    rTNR_HW.TNR_GF_EXP_CURVE_191.bits.TNR_GF_EXPMAX_CURVE191 =
        TNR_gfExpMax[191];
    rTNR_HW.TNR_GF_EXP_CURVE_192.bits.TNR_GF_EXPMAX_CURVE192 =
        TNR_gfExpMax[192];
    rTNR_HW.TNR_GF_EXP_CURVE_193.bits.TNR_GF_EXPMAX_CURVE193 =
        TNR_gfExpMax[193];
    rTNR_HW.TNR_GF_EXP_CURVE_194.bits.TNR_GF_EXPMAX_CURVE194 =
        TNR_gfExpMax[194];
    rTNR_HW.TNR_GF_EXP_CURVE_195.bits.TNR_GF_EXPMAX_CURVE195 =
        TNR_gfExpMax[195];
    rTNR_HW.TNR_GF_EXP_CURVE_196.bits.TNR_GF_EXPMAX_CURVE196 =
        TNR_gfExpMax[196];
    rTNR_HW.TNR_GF_EXP_CURVE_197.bits.TNR_GF_EXPMAX_CURVE197 =
        TNR_gfExpMax[197];
    rTNR_HW.TNR_GF_EXP_CURVE_198.bits.TNR_GF_EXPMAX_CURVE198 =
        TNR_gfExpMax[198];
    rTNR_HW.TNR_GF_EXP_CURVE_199.bits.TNR_GF_EXPMAX_CURVE199 =
        TNR_gfExpMax[199];
    rTNR_HW.TNR_GF_EXP_CURVE_200.bits.TNR_GF_EXPMAX_CURVE200 =
        TNR_gfExpMax[200];
    rTNR_HW.TNR_GF_EXP_CURVE_201.bits.TNR_GF_EXPMAX_CURVE201 =
        TNR_gfExpMax[201];
    rTNR_HW.TNR_GF_EXP_CURVE_202.bits.TNR_GF_EXPMAX_CURVE202 =
        TNR_gfExpMax[202];
    rTNR_HW.TNR_GF_EXP_CURVE_203.bits.TNR_GF_EXPMAX_CURVE203 =
        TNR_gfExpMax[203];
    rTNR_HW.TNR_GF_EXP_CURVE_204.bits.TNR_GF_EXPMAX_CURVE204 =
        TNR_gfExpMax[204];
    rTNR_HW.TNR_GF_EXP_CURVE_205.bits.TNR_GF_EXPMAX_CURVE205 =
        TNR_gfExpMax[205];
    rTNR_HW.TNR_GF_EXP_CURVE_206.bits.TNR_GF_EXPMAX_CURVE206 =
        TNR_gfExpMax[206];
    rTNR_HW.TNR_GF_EXP_CURVE_207.bits.TNR_GF_EXPMAX_CURVE207 =
        TNR_gfExpMax[207];
    rTNR_HW.TNR_GF_EXP_CURVE_208.bits.TNR_GF_EXPMAX_CURVE208 =
        TNR_gfExpMax[208];
    rTNR_HW.TNR_GF_EXP_CURVE_209.bits.TNR_GF_EXPMAX_CURVE209 =
        TNR_gfExpMax[209];
    rTNR_HW.TNR_GF_EXP_CURVE_210.bits.TNR_GF_EXPMAX_CURVE210 =
        TNR_gfExpMax[210];
    rTNR_HW.TNR_GF_EXP_CURVE_211.bits.TNR_GF_EXPMAX_CURVE211 =
        TNR_gfExpMax[211];
    rTNR_HW.TNR_GF_EXP_CURVE_212.bits.TNR_GF_EXPMAX_CURVE212 =
        TNR_gfExpMax[212];
    rTNR_HW.TNR_GF_EXP_CURVE_213.bits.TNR_GF_EXPMAX_CURVE213 =
        TNR_gfExpMax[213];
    rTNR_HW.TNR_GF_EXP_CURVE_214.bits.TNR_GF_EXPMAX_CURVE214 =
        TNR_gfExpMax[214];
    rTNR_HW.TNR_GF_EXP_CURVE_215.bits.TNR_GF_EXPMAX_CURVE215 =
        TNR_gfExpMax[215];
    rTNR_HW.TNR_GF_EXP_CURVE_216.bits.TNR_GF_EXPMAX_CURVE216 =
        TNR_gfExpMax[216];
    rTNR_HW.TNR_GF_EXP_CURVE_217.bits.TNR_GF_EXPMAX_CURVE217 =
        TNR_gfExpMax[217];
    rTNR_HW.TNR_GF_EXP_CURVE_218.bits.TNR_GF_EXPMAX_CURVE218 =
        TNR_gfExpMax[218];
    rTNR_HW.TNR_GF_EXP_CURVE_219.bits.TNR_GF_EXPMAX_CURVE219 =
        TNR_gfExpMax[219];
    rTNR_HW.TNR_GF_EXP_CURVE_220.bits.TNR_GF_EXPMAX_CURVE220 =
        TNR_gfExpMax[220];
    rTNR_HW.TNR_GF_EXP_CURVE_221.bits.TNR_GF_EXPMAX_CURVE221 =
        TNR_gfExpMax[221];
    rTNR_HW.TNR_GF_EXP_CURVE_222.bits.TNR_GF_EXPMAX_CURVE222 =
        TNR_gfExpMax[222];
    rTNR_HW.TNR_GF_EXP_CURVE_223.bits.TNR_GF_EXPMAX_CURVE223 =
        TNR_gfExpMax[223];
    rTNR_HW.TNR_GF_EXP_CURVE_224.bits.TNR_GF_EXPMAX_CURVE224 =
        TNR_gfExpMax[224];
    rTNR_HW.TNR_GF_EXP_CURVE_225.bits.TNR_GF_EXPMAX_CURVE225 =
        TNR_gfExpMax[225];
    rTNR_HW.TNR_GF_EXP_CURVE_226.bits.TNR_GF_EXPMAX_CURVE226 =
        TNR_gfExpMax[226];
    rTNR_HW.TNR_GF_EXP_CURVE_227.bits.TNR_GF_EXPMAX_CURVE227 =
        TNR_gfExpMax[227];
    rTNR_HW.TNR_GF_EXP_CURVE_228.bits.TNR_GF_EXPMAX_CURVE228 =
        TNR_gfExpMax[228];
    rTNR_HW.TNR_GF_EXP_CURVE_229.bits.TNR_GF_EXPMAX_CURVE229 =
        TNR_gfExpMax[229];
    rTNR_HW.TNR_GF_EXP_CURVE_230.bits.TNR_GF_EXPMAX_CURVE230 =
        TNR_gfExpMax[230];
    rTNR_HW.TNR_GF_EXP_CURVE_231.bits.TNR_GF_EXPMAX_CURVE231 =
        TNR_gfExpMax[231];
    rTNR_HW.TNR_GF_EXP_CURVE_232.bits.TNR_GF_EXPMAX_CURVE232 =
        TNR_gfExpMax[232];
    rTNR_HW.TNR_GF_EXP_CURVE_233.bits.TNR_GF_EXPMAX_CURVE233 =
        TNR_gfExpMax[233];
    rTNR_HW.TNR_GF_EXP_CURVE_234.bits.TNR_GF_EXPMAX_CURVE234 =
        TNR_gfExpMax[234];
    rTNR_HW.TNR_GF_EXP_CURVE_235.bits.TNR_GF_EXPMAX_CURVE235 =
        TNR_gfExpMax[235];
    rTNR_HW.TNR_GF_EXP_CURVE_236.bits.TNR_GF_EXPMAX_CURVE236 =
        TNR_gfExpMax[236];
    rTNR_HW.TNR_GF_EXP_CURVE_237.bits.TNR_GF_EXPMAX_CURVE237 =
        TNR_gfExpMax[237];
    rTNR_HW.TNR_GF_EXP_CURVE_238.bits.TNR_GF_EXPMAX_CURVE238 =
        TNR_gfExpMax[238];
    rTNR_HW.TNR_GF_EXP_CURVE_239.bits.TNR_GF_EXPMAX_CURVE239 =
        TNR_gfExpMax[239];
    rTNR_HW.TNR_GF_EXP_CURVE_240.bits.TNR_GF_EXPMAX_CURVE240 =
        TNR_gfExpMax[240];
    rTNR_HW.TNR_GF_EXP_CURVE_241.bits.TNR_GF_EXPMAX_CURVE241 =
        TNR_gfExpMax[241];
    rTNR_HW.TNR_GF_EXP_CURVE_242.bits.TNR_GF_EXPMAX_CURVE242 =
        TNR_gfExpMax[242];
    rTNR_HW.TNR_GF_EXP_CURVE_243.bits.TNR_GF_EXPMAX_CURVE243 =
        TNR_gfExpMax[243];
    rTNR_HW.TNR_GF_EXP_CURVE_244.bits.TNR_GF_EXPMAX_CURVE244 =
        TNR_gfExpMax[244];
    rTNR_HW.TNR_GF_EXP_CURVE_245.bits.TNR_GF_EXPMAX_CURVE245 =
        TNR_gfExpMax[245];
    rTNR_HW.TNR_GF_EXP_CURVE_246.bits.TNR_GF_EXPMAX_CURVE246 =
        TNR_gfExpMax[246];
    rTNR_HW.TNR_GF_EXP_CURVE_247.bits.TNR_GF_EXPMAX_CURVE247 =
        TNR_gfExpMax[247];
    rTNR_HW.TNR_GF_EXP_CURVE_248.bits.TNR_GF_EXPMAX_CURVE248 =
        TNR_gfExpMax[248];
    rTNR_HW.TNR_GF_EXP_CURVE_249.bits.TNR_GF_EXPMAX_CURVE249 =
        TNR_gfExpMax[249];
    rTNR_HW.TNR_GF_EXP_CURVE_250.bits.TNR_GF_EXPMAX_CURVE250 =
        TNR_gfExpMax[250];
    rTNR_HW.TNR_GF_EXP_CURVE_251.bits.TNR_GF_EXPMAX_CURVE251 =
        TNR_gfExpMax[251];
    rTNR_HW.TNR_GF_EXP_CURVE_252.bits.TNR_GF_EXPMAX_CURVE252 =
        TNR_gfExpMax[252];
    rTNR_HW.TNR_GF_EXP_CURVE_253.bits.TNR_GF_EXPMAX_CURVE253 =
        TNR_gfExpMax[253];
    rTNR_HW.TNR_GF_EXP_CURVE_254.bits.TNR_GF_EXPMAX_CURVE254 =
        TNR_gfExpMax[254];
    rTNR_HW.TNR_GF_EXP_CURVE_255.bits.TNR_GF_EXPMAX_CURVE255 =
        TNR_gfExpMax[255];
  }
  // Global frequency analysis
  // HW C model
  // gf' = 2^7 * (gf * (1 - Min) + 2^8 * Min), Min:0.45, gf: 0~256, gf':
  // (Min*2^15)~(2^15)
  //             gfNewWeight
  //                 |
  //       2^8 * 2^7-|-  /
  //                 |  /
  // 2^8 * min * 2^7-|-/
  //      (0~1)    0-|___________ gfWeight
  //                 0   2^8
  // gfNewWeight = clip(int32(gfWeight * gf_limit_m_inv + gf_thd_rate_min * (1
  // << 7)), (1 << (TNR_SHIFT_BIT_GFWT + 7)), 0);
  float GF_THD_RATE_MIN =
      static_cast<float>(rTNR_SW.TNR_GF_THD_RATE_MIN) / 256.0;
  rTNR_HW.TNR_GLOBAL_FREQUENCY_ANALYSIS2.bits.TNR_GF_THD_RATE_MIN =
      CLIP(static_cast<int>(GF_THD_RATE_MIN * 256 + 0.5), 0, 256);
  rTNR_HW.TNR_GLOBAL_FREQUENCY_ANALYSIS2.bits.TNR_GF_THD_LIMIT_M_INV =
      CLIP(static_cast<int>((1 - GF_THD_RATE_MIN) * 128), 0, 128);
  // Adjust alpha value according to gfWeight
  // (alphaAdaptive tends to be smaller)

  rTNR_HW.TNR_GLOBAL_FREQUENCY_ANALYSIS3.bits.TNR_GF_ALP_RATE_MIN_Y =
      CLIP(rTNR_SW.TNR_GF_ALP_RATE_MIN, 0, 255);
  rTNR_HW.TNR_GLOBAL_FREQUENCY_ANALYSIS3.bits.TNR_GF_ALP_RATE_MIN_UV = 255;
  int GF_COEF_A[5] = {2, -4, 4, -4, 2};
  int GF_COEF_B[5] = {0, -4, 8, -4, 0};
  int GF_COEF_C[5] = {-4, 0, 8, 0, -4};
  rTNR_HW.TNR_GLOBAL_FREQUENCY_COEFFICIENT0.bits.TNR_GF_COEF_A0 =
      CLIP(GF_COEF_A[0] >= 0 ? GF_COEF_A[0] : 256 + GF_COEF_A[0], 0, 255);
  rTNR_HW.TNR_GLOBAL_FREQUENCY_COEFFICIENT0.bits.TNR_GF_COEF_A1 =
      CLIP(GF_COEF_A[1] >= 0 ? GF_COEF_A[1] : 256 + GF_COEF_A[1], 0, 255);
  rTNR_HW.TNR_GLOBAL_FREQUENCY_COEFFICIENT0.bits.TNR_GF_COEF_A2 =
      CLIP(GF_COEF_A[2] >= 0 ? GF_COEF_A[2] : 256 + GF_COEF_A[2], 0, 255);
  rTNR_HW.TNR_GLOBAL_FREQUENCY_COEFFICIENT1.bits.TNR_GF_COEF_A3 =
      CLIP(GF_COEF_A[3] >= 0 ? GF_COEF_A[3] : 256 + GF_COEF_A[3], 0, 255);
  rTNR_HW.TNR_GLOBAL_FREQUENCY_COEFFICIENT1.bits.TNR_GF_COEF_A4 =
      CLIP(GF_COEF_A[4] >= 0 ? GF_COEF_A[4] : 256 + GF_COEF_A[4], 0, 255);
  rTNR_HW.TNR_GLOBAL_FREQUENCY_COEFFICIENT2.bits.TNR_GF_COEF_B0 =
      CLIP(GF_COEF_B[0] >= 0 ? GF_COEF_B[0] : 256 + GF_COEF_B[0], 0, 255);
  rTNR_HW.TNR_GLOBAL_FREQUENCY_COEFFICIENT2.bits.TNR_GF_COEF_B1 =
      CLIP(GF_COEF_B[1] >= 0 ? GF_COEF_B[1] : 256 + GF_COEF_B[1], 0, 255);
  rTNR_HW.TNR_GLOBAL_FREQUENCY_COEFFICIENT2.bits.TNR_GF_COEF_B2 =
      CLIP(GF_COEF_B[2] >= 0 ? GF_COEF_B[2] : 256 + GF_COEF_B[2], 0, 255);
  rTNR_HW.TNR_GLOBAL_FREQUENCY_COEFFICIENT3.bits.TNR_GF_COEF_B3 =
      CLIP(GF_COEF_B[3] >= 0 ? GF_COEF_B[3] : 256 + GF_COEF_B[3], 0, 255);
  rTNR_HW.TNR_GLOBAL_FREQUENCY_COEFFICIENT3.bits.TNR_GF_COEF_B4 =
      CLIP(GF_COEF_B[4] >= 0 ? GF_COEF_B[4] : 256 + GF_COEF_B[4], 0, 255);
  rTNR_HW.TNR_GLOBAL_FREQUENCY_COEFFICIENT4.bits.TNR_GF_COEF_C0 =
      CLIP(GF_COEF_C[0] >= 0 ? GF_COEF_C[0] : 256 + GF_COEF_C[0], 0, 255);
  rTNR_HW.TNR_GLOBAL_FREQUENCY_COEFFICIENT4.bits.TNR_GF_COEF_C1 =
      CLIP(GF_COEF_C[1] >= 0 ? GF_COEF_C[1] : 256 + GF_COEF_C[1], 0, 255);
  rTNR_HW.TNR_GLOBAL_FREQUENCY_COEFFICIENT4.bits.TNR_GF_COEF_C2 =
      CLIP(GF_COEF_C[2] >= 0 ? GF_COEF_C[2] : 256 + GF_COEF_C[2], 0, 255);
  rTNR_HW.TNR_GLOBAL_FREQUENCY_COEFFICIENT5.bits.TNR_GF_COEF_C3 =
      CLIP(GF_COEF_C[3] >= 0 ? GF_COEF_C[3] : 256 + GF_COEF_C[3], 0, 255);
  rTNR_HW.TNR_GLOBAL_FREQUENCY_COEFFICIENT5.bits.TNR_GF_COEF_C4 =
      CLIP(GF_COEF_C[4] >= 0 ? GF_COEF_C[4] : 256 + GF_COEF_C[4], 0, 255);
  rTNR_HW.TNR_GLOBAL_FREQUENCY_STATISTICS0.bits.TNR_GF_SAMPLING =
      CLIP(scale_total - 1 - scale_index, 0, 15);

  // Noise estimation
  // ----------------------------------------------------------------

  // ----------------------- Detection stage ------------------------
  // UPNR
  if (scale_index == 0) {
    rTNR_HW.TNR_UPNR.bits.TNR_UPNR_IMG_Y_BLD = rTNR_SW.TNR_UPNR_IMG_Y_BLD_S0;
    rTNR_HW.TNR_UPNR.bits.TNR_UPNR_IMG_C_BLD = rTNR_SW.TNR_UPNR_IMG_C_BLD_S0;
  } else if (scale_index == 1) {
    rTNR_HW.TNR_UPNR.bits.TNR_UPNR_IMG_Y_BLD = rTNR_SW.TNR_UPNR_IMG_Y_BLD_S1;
    rTNR_HW.TNR_UPNR.bits.TNR_UPNR_IMG_C_BLD = rTNR_SW.TNR_UPNR_IMG_C_BLD_S1;
  } else if (scale_index == 2) {
    rTNR_HW.TNR_UPNR.bits.TNR_UPNR_IMG_Y_BLD = rTNR_SW.TNR_UPNR_IMG_Y_BLD_S2;
    rTNR_HW.TNR_UPNR.bits.TNR_UPNR_IMG_C_BLD = rTNR_SW.TNR_UPNR_IMG_C_BLD_S2;
  } else if (scale_index == 3) {
    rTNR_HW.TNR_UPNR.bits.TNR_UPNR_IMG_Y_BLD = rTNR_SW.TNR_UPNR_IMG_Y_BLD_S3;
    rTNR_HW.TNR_UPNR.bits.TNR_UPNR_IMG_C_BLD = rTNR_SW.TNR_UPNR_IMG_C_BLD_S3;
  } else if (scale_index == 4) {
    rTNR_HW.TNR_UPNR.bits.TNR_UPNR_IMG_Y_BLD = rTNR_SW.TNR_UPNR_IMG_Y_BLD_S4;
    rTNR_HW.TNR_UPNR.bits.TNR_UPNR_IMG_C_BLD = rTNR_SW.TNR_UPNR_IMG_C_BLD_S4;
  } else {
    rTNR_HW.TNR_UPNR.bits.TNR_UPNR_IMG_Y_BLD = rTNR_SW.TNR_UPNR_IMG_Y_BLD_S5;
    rTNR_HW.TNR_UPNR.bits.TNR_UPNR_IMG_C_BLD = rTNR_SW.TNR_UPNR_IMG_C_BLD_S5;
  }
  // Multi-scale rolling
  rTNR_HW.TNR_TEMPORAL.bits.TNR_RA_EN = rTNR_SW.TNR_RA_EN;
  rTNR_HW.TNR_MULTISCALE_ROLLING.bits.TNR_MS_ROLL_SCALE =
      CLIP(rTNR_SW.TNR_MS_ROLL_SCALE, 0, 15);
  /*
   * In python
   * isp_settings['TNR_D1A_MS_ROLL_RATIO'] =
   * np.clip(float(fw_settings['MULTISCALE_ROLLING']['MS_ROLL_RATIO'+str(scale)])*(1<<14)
   * * ((rTNR_SW.TNR_MS_ROLL_RATIO1/255)*3 +
   * 1),0,32767) Let x = rTNR_SW..TNR_MS_ROLL_RATIO1 y =
   * TNR_MS_ROLL_RATIO1 due to x / 255 * 3 == x * 12 / 1024 y * (x / 255 * 3 +1)
   * ==> y * x * 12 / 1024 + y
   */
  // if (TNR_FB_ROLL == 1) {
  //   if (scale_index == 0)
  //     rTNR_HW.TNR_MULTISCALE_ROLLING.bits.TNR_MS_ROLL_RATIO = 0;
  //   else if (scale_index == 1)
  //     rTNR_HW.TNR_MULTISCALE_ROLLING.bits.TNR_MS_ROLL_RATIO =
  //        CLIP(rTNR_SW.TNR_MS_ROLL_RATIO1 *
  //             TNR_FB_RATE * 12 / 1024 +
  //             rTNR_SW.TNR_MS_ROLL_RATIO1,
  //             0, 32767);
  //   else if (scale_index == 2)
  //     rTNR_HW.TNR_MULTISCALE_ROLLING.bits.TNR_MS_ROLL_RATIO =
  //        CLIP(rTNR_SW.TNR_MS_ROLL_RATIO2 *
  //             TNR_FB_RATE * 12 / 1024 +
  //             rTNR_SW.TNR_MS_ROLL_RATIO2,
  //             0, 32767);
  //   else if (scale_index == 3)
  //     rTNR_HW.TNR_MULTISCALE_ROLLING.bits.TNR_MS_ROLL_RATIO =
  //        CLIP(rTNR_SW.TNR_MS_ROLL_RATIO3 *
  //             TNR_FB_RATE * 12 / 1024 +
  //             rTNR_SW.TNR_MS_ROLL_RATIO3,
  //             0, 32767);
  //   else if (scale_index == 4)
  //     rTNR_HW.TNR_MULTISCALE_ROLLING.bits.TNR_MS_ROLL_RATIO =
  //        CLIP(rTNR_SW.TNR_MS_ROLL_RATIO4 *
  //             TNR_FB_RATE * 12 / 1024 +
  //             rTNR_SW.TNR_MS_ROLL_RATIO4,
  //             0, 32767);
  //   else
  //     rTNR_HW.TNR_MULTISCALE_ROLLING.bits.TNR_MS_ROLL_RATIO =
  //        CLIP(rTNR_SW.TNR_MS_ROLL_RATIO5 *
  //             TNR_FB_RATE * 12 / 1024 +
  //             rTNR_SW.TNR_MS_ROLL_RATIO5,
  //             0, 32767);
  // } else {
  if (scale_index == 0)
    rTNR_HW.TNR_MULTISCALE_ROLLING.bits.TNR_MS_ROLL_RATIO = 0;
  else if (scale_index == 1)
    rTNR_HW.TNR_MULTISCALE_ROLLING.bits.TNR_MS_ROLL_RATIO =
        CLIP(rTNR_SW.TNR_MS_ROLL_RATIO1, 0, 32767);
  else if (scale_index == 2)
    rTNR_HW.TNR_MULTISCALE_ROLLING.bits.TNR_MS_ROLL_RATIO =
        CLIP(rTNR_SW.TNR_MS_ROLL_RATIO2, 0, 32767);
  else if (scale_index == 3)
    rTNR_HW.TNR_MULTISCALE_ROLLING.bits.TNR_MS_ROLL_RATIO =
        CLIP(rTNR_SW.TNR_MS_ROLL_RATIO3, 0, 32767);
  else if (scale_index == 4)
    rTNR_HW.TNR_MULTISCALE_ROLLING.bits.TNR_MS_ROLL_RATIO =
        CLIP(rTNR_SW.TNR_MS_ROLL_RATIO4, 0, 32767);
  else
    rTNR_HW.TNR_MULTISCALE_ROLLING.bits.TNR_MS_ROLL_RATIO =
        CLIP(rTNR_SW.TNR_MS_ROLL_RATIO5, 0, 32767);
  // }
  if (scale_index == 0)
    rTNR_HW.TNR_MULTISCALE_ROLLING2.bits.TNR_MS_ROLL_THD = 0;
  else if (scale_index == 1)
    rTNR_HW.TNR_MULTISCALE_ROLLING2.bits.TNR_MS_ROLL_THD =
        CLIP(rTNR_SW.TNR_MS_ROLL_THD1, 0, 255);
  else if (scale_index == 2)
    rTNR_HW.TNR_MULTISCALE_ROLLING2.bits.TNR_MS_ROLL_THD =
        CLIP(rTNR_SW.TNR_MS_ROLL_THD2, 0, 255);
  else if (scale_index == 3)
    rTNR_HW.TNR_MULTISCALE_ROLLING2.bits.TNR_MS_ROLL_THD =
        CLIP(rTNR_SW.TNR_MS_ROLL_THD3, 0, 255);
  else if (scale_index == 4)
    rTNR_HW.TNR_MULTISCALE_ROLLING2.bits.TNR_MS_ROLL_THD =
        CLIP(rTNR_SW.TNR_MS_ROLL_THD4, 0, 255);
  else
    rTNR_HW.TNR_MULTISCALE_ROLLING2.bits.TNR_MS_ROLL_THD =
        CLIP(rTNR_SW.TNR_MS_ROLL_THD5, 0, 255);
  rTNR_HW.TNR_MS_ROLL.bits.TNR_MS_ROLL_MODE = rTNR_SW.TNR_MS_ROLL_MODE;

  // Multi-scale accumulation
  rTNR_HW.TNR_MULTISCALE_ACCUMULATION.bits.TNR_MS_ACCU_SCALE =
      rTNR_SW.TNR_MS_ACCU_SCALE;
  if (scale_index == 0)
    rTNR_HW.TNR_MULTISCALE_ACCUMULATION.bits.TNR_MS_ACCU_RATIO =
        rTNR_SW.TNR_MS_ACCU_RATIO0;
  else if (scale_index == 1)
    rTNR_HW.TNR_MULTISCALE_ACCUMULATION.bits.TNR_MS_ACCU_RATIO =
        rTNR_SW.TNR_MS_ACCU_RATIO1;
  else if (scale_index == 2)
    rTNR_HW.TNR_MULTISCALE_ACCUMULATION.bits.TNR_MS_ACCU_RATIO =
        rTNR_SW.TNR_MS_ACCU_RATIO2;
  else if (scale_index == 3)
    rTNR_HW.TNR_MULTISCALE_ACCUMULATION.bits.TNR_MS_ACCU_RATIO =
        rTNR_SW.TNR_MS_ACCU_RATIO3;
  else
    rTNR_HW.TNR_MULTISCALE_ACCUMULATION.bits.TNR_MS_ACCU_RATIO =
        rTNR_SW.TNR_MS_ACCU_RATIO4;

  // Confidence for detection
  rTNR_HW.TNR_DE_CONF.bits.TNR_CONF_FD_MIN = rTNR_SW.TNR_CONF_FD_MIN;
  rTNR_HW.TNR_DE_CONF.bits.TNR_CONF_GD_MIN = rTNR_SW.TNR_CONF_GD_MIN;
  rTNR_HW.TNR_DE_CONF.bits.TNR_CONF_MD_MIN = rTNR_SW.TNR_CONF_MD_MIN;

  // Motion detection
  rTNR_HW.TNR_TEMPORAL.bits.TNR_DS_EN = rTNR_SW.TNR_DS_EN;
  rTNR_HW.TNR_MOTION_DETECTION_0.bits.TNR_DE_MODE = rTNR_SW.TNR_DE_MODE;
  rTNR_HW.TNR_RG_DIFFERENCE.bits.TNR_RG_GD_EN = rTNR_SW.TNR_RG_EN;
  rTNR_HW.TNR_RG_DIFFERENCE.bits.TNR_RG_MD_EN = rTNR_SW.TNR_RG_EN;
  rTNR_HW.TNR_RG_DIFFERENCE.bits.TNR_RG_GD_SG = rTNR_SW.TNR_RG_STRENGTH;
  rTNR_HW.TNR_RG_DIFFERENCE.bits.TNR_RG_MD_SG = rTNR_SW.TNR_RG_STRENGTH;

  // Temporal-spatial prior
  rTNR_HW.TNR_PRIOR_STA.bits.TNR_PR_DET_EN = rTNR_SW.TNR_PR_DET_EN;
  rTNR_HW.TNR_PRIOR_STA.bits.TNR_PR_BLD_EN = rTNR_SW.TNR_PR_BLD_EN;
  rTNR_HW.TNR_PRIOR_STA.bits.TNR_PR_AME_EN = rTNR_SW.TNR_PR_AME_EN;
  rTNR_HW.TNR_PR_FD_0.bits.TNR_PR_FD_SPA0 = 48;  // rTNR_SW.TNR_PR_FD_SPA0;
  rTNR_HW.TNR_PR_FD_0.bits.TNR_PR_FD_SPA1 = 8;   // rTNR_SW.TNR_PR_FD_SPA1;
  rTNR_HW.TNR_PR_FD_0.bits.TNR_PR_FD_SPA2 = 0;   // rTNR_SW.TNR_PR_FD_SPA2;
  rTNR_HW.TNR_PR_FD_1.bits.TNR_PR_FD_TEM0 = 16;  // rTNR_SW.TNR_PR_FD_TEM0;
  rTNR_HW.TNR_PR_FD_1.bits.TNR_PR_FD_TEM1 = 8;   // rTNR_SW.TNR_PR_FD_TEM1;
  rTNR_HW.TNR_PR_FD_1.bits.TNR_PR_FD_TEM2 = 0;   // rTNR_SW.TNR_PR_FD_TEM2;
  rTNR_HW.TNR_PR_FD_2.bits.TNR_PR_FD_AIM0 = 0;   // rTNR_SW.TNR_PR_FD_AIM0;
  rTNR_HW.TNR_PR_FD_2.bits.TNR_PR_FD_AIM1 = 0;   // rTNR_SW.TNR_PR_FD_AIM1;
  rTNR_HW.TNR_PR_FD_2.bits.TNR_PR_FD_AIM2 = 0;   // rTNR_SW.TNR_PR_FD_AIM2;
  rTNR_HW.TNR_PR_FD_2.bits.TNR_PR_FD_MODE = 0;   // rTNR_SW.TNR_PR_FD_MODE;
  rTNR_HW.TNR_PR_GD_0.bits.TNR_PR_GD_SPA0 = 48;  // rTNR_SW.TNR_PR_GD_SPA0;
  rTNR_HW.TNR_PR_GD_0.bits.TNR_PR_GD_SPA1 = 8;   // rTNR_SW.TNR_PR_GD_SPA1;
  rTNR_HW.TNR_PR_GD_0.bits.TNR_PR_GD_SPA2 = 0;   // rTNR_SW.TNR_PR_GD_SPA2;
  rTNR_HW.TNR_PR_GD_1.bits.TNR_PR_GD_TEM0 = 16;  // rTNR_SW.TNR_PR_GD_TEM0;
  rTNR_HW.TNR_PR_GD_1.bits.TNR_PR_GD_TEM1 = 8;   // rTNR_SW.TNR_PR_GD_TEM1;
  rTNR_HW.TNR_PR_GD_1.bits.TNR_PR_GD_TEM2 = 0;   // rTNR_SW.TNR_PR_GD_TEM2;
  rTNR_HW.TNR_PR_GD_2.bits.TNR_PR_GD_AIM0 = 16;  // rTNR_SW.TNR_PR_GD_AIM0;
  rTNR_HW.TNR_PR_GD_2.bits.TNR_PR_GD_AIM1 = 8;   // rTNR_SW.TNR_PR_GD_AIM1;
  rTNR_HW.TNR_PR_GD_2.bits.TNR_PR_GD_AIM2 = 0;   // rTNR_SW.TNR_PR_GD_AIM2;
  rTNR_HW.TNR_PR_GD_2.bits.TNR_PR_GD_MODE = 0;   // rTNR_SW.TNR_PR_GD_MODE;
  rTNR_HW.TNR_PR_MD_0.bits.TNR_PR_MD_SPA0 = 48;  // rTNR_SW.TNR_PR_MD_SPA0;
  rTNR_HW.TNR_PR_MD_0.bits.TNR_PR_MD_SPA1 = 8;   // rTNR_SW.TNR_PR_MD_SPA1;
  rTNR_HW.TNR_PR_MD_0.bits.TNR_PR_MD_SPA2 = 0;   // rTNR_SW.TNR_PR_MD_SPA2;
  rTNR_HW.TNR_PR_MD_1.bits.TNR_PR_MD_TEM0 = 16;  // rTNR_SW.TNR_PR_MD_TEM0;
  rTNR_HW.TNR_PR_MD_1.bits.TNR_PR_MD_TEM1 = 8;   // rTNR_SW.TNR_PR_MD_TEM1;
  rTNR_HW.TNR_PR_MD_1.bits.TNR_PR_MD_TEM2 = 0;   // rTNR_SW.TNR_PR_MD_TEM2;
  rTNR_HW.TNR_PR_MD_2.bits.TNR_PR_MD_AIM0 = 16;  // rTNR_SW.TNR_PR_MD_AIM0;
  rTNR_HW.TNR_PR_MD_2.bits.TNR_PR_MD_AIM1 = 8;   // rTNR_SW.TNR_PR_MD_AIM1;
  rTNR_HW.TNR_PR_MD_2.bits.TNR_PR_MD_AIM2 = 0;   // rTNR_SW.TNR_PR_MD_AIM2;
  rTNR_HW.TNR_PR_MD_2.bits.TNR_PR_MD_MODE = 0;   // rTNR_SW.TNR_PR_MD_MODE;
  rTNR_HW.TNR_PR_RD_0.bits.TNR_PR_RD_SPA0 = 48;  // rTNR_SW.TNR_PR_RD_SPA0;
  rTNR_HW.TNR_PR_RD_0.bits.TNR_PR_RD_SPA1 = 8;   // rTNR_SW.TNR_PR_RD_SPA1;
  rTNR_HW.TNR_PR_RD_0.bits.TNR_PR_RD_SPA2 = 0;   // rTNR_SW.TNR_PR_RD_SPA2;
  rTNR_HW.TNR_PR_RD_1.bits.TNR_PR_RD_TEM0 = 16;  // rTNR_SW.TNR_PR_RD_TEM0;
  rTNR_HW.TNR_PR_RD_1.bits.TNR_PR_RD_TEM1 = 8;   // rTNR_SW.TNR_PR_RD_TEM1;
  rTNR_HW.TNR_PR_RD_1.bits.TNR_PR_RD_TEM2 = 0;   // rTNR_SW.TNR_PR_RD_TEM2;
  rTNR_HW.TNR_PR_RD_2.bits.TNR_PR_RD_AIM0 = 16;  // rTNR_SW.TNR_PR_RD_AIM0;
  rTNR_HW.TNR_PR_RD_2.bits.TNR_PR_RD_AIM1 = 8;   // rTNR_SW.TNR_PR_RD_AIM1;
  rTNR_HW.TNR_PR_RD_2.bits.TNR_PR_RD_AIM2 = 0;   // rTNR_SW.TNR_PR_RD_AIM2;
  rTNR_HW.TNR_PR_RD_2.bits.TNR_PR_RD_MODE = 0;   // rTNR_SW.TNR_PR_RD_MODE;

  // Frequency difference
  rTNR_HW.TNR_FREQUENCY_DIFFERENCE.bits.TNR_FD_LFA_MODE =
      rTNR_SW.TNR_FD_LFA_MODE;  // MFNR: 1, MCNR: 0
  if (scale_index == 0)
    rTNR_HW.TNR_FREQUENCY_DIFFERENCE.bits.TNR_FD_SLOPE =
        CLIP(rTNR_SW.TNR_FD_SLOPE0, 0, 63);
  else if (scale_index == 1)
    rTNR_HW.TNR_FREQUENCY_DIFFERENCE.bits.TNR_FD_SLOPE =
        CLIP(rTNR_SW.TNR_FD_SLOPE1, 0, 63);
  else if (scale_index == 2)
    rTNR_HW.TNR_FREQUENCY_DIFFERENCE.bits.TNR_FD_SLOPE =
        CLIP(rTNR_SW.TNR_FD_SLOPE2, 0, 63);
  else if (scale_index == 3)
    rTNR_HW.TNR_FREQUENCY_DIFFERENCE.bits.TNR_FD_SLOPE =
        CLIP(rTNR_SW.TNR_FD_SLOPE3, 0, 63);
  else if (scale_index == 4)
    rTNR_HW.TNR_FREQUENCY_DIFFERENCE.bits.TNR_FD_SLOPE =
        CLIP(rTNR_SW.TNR_FD_SLOPE4, 0, 63);
  else
    rTNR_HW.TNR_FREQUENCY_DIFFERENCE.bits.TNR_FD_SLOPE =
        CLIP(rTNR_SW.TNR_FD_SLOPE5, 0, 63);
  if (scale_index == 0)
    rTNR_HW.TNR_FREQUENCY_DIFFERENCE.bits.TNR_FD_INTE_DEGR =
        CLIP(rTNR_SW.TNR_FD_THD0 * rTNR_SW.TNR_FD_DEGRA_RATE, 0, 16383);
  else if (scale_index == 1)
    rTNR_HW.TNR_FREQUENCY_DIFFERENCE.bits.TNR_FD_INTE_DEGR =
        CLIP(rTNR_SW.TNR_FD_THD1 * rTNR_SW.TNR_FD_DEGRA_RATE, 0, 16383);
  else if (scale_index == 2)
    rTNR_HW.TNR_FREQUENCY_DIFFERENCE.bits.TNR_FD_INTE_DEGR =
        CLIP(rTNR_SW.TNR_FD_THD2 * rTNR_SW.TNR_FD_DEGRA_RATE, 0, 16383);
  else if (scale_index == 3)
    rTNR_HW.TNR_FREQUENCY_DIFFERENCE.bits.TNR_FD_INTE_DEGR =
        CLIP(rTNR_SW.TNR_FD_THD3 * rTNR_SW.TNR_FD_DEGRA_RATE, 0, 16383);
  else if (scale_index == 4)
    rTNR_HW.TNR_FREQUENCY_DIFFERENCE.bits.TNR_FD_INTE_DEGR =
        CLIP(rTNR_SW.TNR_FD_THD4 * rTNR_SW.TNR_FD_DEGRA_RATE, 0, 16383);
  else
    rTNR_HW.TNR_FREQUENCY_DIFFERENCE.bits.TNR_FD_INTE_DEGR =
        CLIP(rTNR_SW.TNR_FD_THD5 * rTNR_SW.TNR_FD_DEGRA_RATE, 0, 16383);
  // Band-pass filter
  int fd_filter_kernel_c0 = CLIP(rTNR_SW.TNR_FD_KERNEL_C0, 0, 255);
  int fd_filter_kernel_c1 = CLIP(rTNR_SW.TNR_FD_KERNEL_C1, 0, 255);
  int fd_filter_kernel_c2 = CLIP(rTNR_SW.TNR_FD_KERNEL_C2, 0, 255);
  int fd_filter_kernel_c3 = CLIP(rTNR_SW.TNR_FD_KERNEL_C3, 0, 255);
  int fd_filter_kernel_c4 = CLIP(rTNR_SW.TNR_FD_KERNEL_C4, 0, 255);
  int fd_filter_kernel_c5 = CLIP(rTNR_SW.TNR_FD_KERNEL_C5, 0, 255);
  if ((fd_filter_kernel_c0 == 0) && (fd_filter_kernel_c1 == 0) &&
      (fd_filter_kernel_c2 == 0) && (fd_filter_kernel_c3 == 0) &&
      (fd_filter_kernel_c4 == 0) && (fd_filter_kernel_c5 == 0)) {
    //  0 ~  7:  cur std 20, pre std 7
    //  8 ~ 15:  cur std 20, pre std 10
    // 16 ~ 23:  cur std 20, pre std 15
    int kernel_bank[24][6] = {
        {2, 1, 1, 0, 0, 126},        {3, 2, 2, 0, 127, 125},
        {6, 4, 3, 0, 126, 123},      {13, 9, 5, 127, 124, 118},
        {29, 19, 10, 125, 120, 110}, {33, 18, 8, 124, 119, 115},
        {39, 15, 2, 122, 121, 121},  {44, 6, 125, 123, 124, 125},
        {1, 1, 0, 0, 0, 127},        {2, 1, 1, 0, 0, 126},
        {2, 1, 2, 0, 127, 126},      {5, 4, 2, 0, 126, 124},
        {11, 8, 4, 127, 125, 119},   {24, 16, 9, 125, 122, 113},
        {58, 31, 13, 119, 114, 108}, {34, 13, 2, 122, 122, 123},
        {1, 0, 0, 0, 0, 127},        {0, 0, 1, 0, 0, 127},
        {1, 1, 0, 0, 127, 127},      {3, 2, 1, 0, 127, 125},
        {5, 4, 3, 0, 127, 123},      {11, 8, 5, 127, 125, 120},
        {26, 17, 9, 126, 121, 114},  {62, 32, 12, 118, 113, 109}};

    int kernel_index;
    if (scale_index == 0)
      kernel_index = CLIP(rTNR_SW.TNR_FD_COEF_SEL0, 0, 23);
    else if (scale_index == 1)
      kernel_index = CLIP(rTNR_SW.TNR_FD_COEF_SEL1, 0, 23);
    else if (scale_index == 2)
      kernel_index = CLIP(rTNR_SW.TNR_FD_COEF_SEL2, 0, 23);
    else if (scale_index == 3)
      kernel_index = CLIP(rTNR_SW.TNR_FD_COEF_SEL3, 0, 23);
    else if (scale_index == 4)
      kernel_index = CLIP(rTNR_SW.TNR_FD_COEF_SEL4, 0, 23);
    else
      kernel_index = CLIP(rTNR_SW.TNR_FD_COEF_SEL5, 0, 23);
    fd_filter_kernel_c0 = kernel_bank[kernel_index][0];
    fd_filter_kernel_c1 = kernel_bank[kernel_index][1];
    fd_filter_kernel_c2 = kernel_bank[kernel_index][2];
    fd_filter_kernel_c3 = kernel_bank[kernel_index][3];
    fd_filter_kernel_c4 = kernel_bank[kernel_index][4];
    fd_filter_kernel_c5 = kernel_bank[kernel_index][5];
  }
  rTNR_HW.TNR_FREQUENCY_BANDPASS_FILTER0.bits.TNR_FD_FILTER_KERNEL_C0 =
      fd_filter_kernel_c0;
  rTNR_HW.TNR_FREQUENCY_BANDPASS_FILTER0.bits.TNR_FD_FILTER_KERNEL_C1 =
      fd_filter_kernel_c1;
  rTNR_HW.TNR_FREQUENCY_BANDPASS_FILTER0.bits.TNR_FD_FILTER_KERNEL_C2 =
      fd_filter_kernel_c2;
  rTNR_HW.TNR_FREQUENCY_BANDPASS_FILTER0.bits.TNR_FD_FILTER_KERNEL_C3 =
      fd_filter_kernel_c3;
  rTNR_HW.TNR_FREQUENCY_BANDPASS_FILTER1.bits.TNR_FD_FILTER_KERNEL_C4 =
      fd_filter_kernel_c4;
  rTNR_HW.TNR_FREQUENCY_BANDPASS_FILTER1.bits.TNR_FD_FILTER_KERNEL_C5 =
      fd_filter_kernel_c5;
  // MFNR only
  rTNR_HW.TNR_FREQUENCY_BANDPASS_FILTER1.bits.TNR_FD_FILTER_NORMALIZE_INV = 72;

  // Frequency adaptive adjustment
  rTNR_HW.TNR_FD_ADAPTIVE_ADJUSTMENT_0.bits.TNR_FD_AA_EN = rTNR_SW.TNR_FD_AA_EN;
  rTNR_HW.TNR_FD_ADAPTIVE_ADJUSTMENT_0.bits.TNR_FD_AA_RATE_MIN =
      rTNR_SW.TNR_FD_AA_RATE_MIN;
  rTNR_HW.TNR_FD_ADAPTIVE_ADJUSTMENT_0.bits.TNR_FD_AA_RATE_MAX =
      rTNR_SW.TNR_FD_AA_RATE_MAX;
  if (scale_index == 0) {
    rTNR_HW.TNR_FD_ADAPTIVE_ADJUSTMENT_0.bits.TNR_FD_AA_THD1 =
        rTNR_SW.TNR_FD_AA_THD1_S0;
    rTNR_HW.TNR_FD_ADAPTIVE_ADJUSTMENT_1.bits.TNR_FD_AA_THD2 =
        rTNR_SW.TNR_FD_AA_THD2_S0;
  } else if (scale_index == 1) {
    rTNR_HW.TNR_FD_ADAPTIVE_ADJUSTMENT_0.bits.TNR_FD_AA_THD1 =
        rTNR_SW.TNR_FD_AA_THD1_S1;
    rTNR_HW.TNR_FD_ADAPTIVE_ADJUSTMENT_1.bits.TNR_FD_AA_THD2 =
        rTNR_SW.TNR_FD_AA_THD2_S1;
  } else if (scale_index == 2) {
    rTNR_HW.TNR_FD_ADAPTIVE_ADJUSTMENT_0.bits.TNR_FD_AA_THD1 =
        rTNR_SW.TNR_FD_AA_THD1_S2;
    rTNR_HW.TNR_FD_ADAPTIVE_ADJUSTMENT_1.bits.TNR_FD_AA_THD2 =
        rTNR_SW.TNR_FD_AA_THD2_S2;
  } else if (scale_index == 3) {
    rTNR_HW.TNR_FD_ADAPTIVE_ADJUSTMENT_0.bits.TNR_FD_AA_THD1 =
        rTNR_SW.TNR_FD_AA_THD1_S3;
    rTNR_HW.TNR_FD_ADAPTIVE_ADJUSTMENT_1.bits.TNR_FD_AA_THD2 =
        rTNR_SW.TNR_FD_AA_THD2_S3;
  } else if (scale_index == 4) {
    rTNR_HW.TNR_FD_ADAPTIVE_ADJUSTMENT_0.bits.TNR_FD_AA_THD1 =
        rTNR_SW.TNR_FD_AA_THD1_S4;
    rTNR_HW.TNR_FD_ADAPTIVE_ADJUSTMENT_1.bits.TNR_FD_AA_THD2 =
        rTNR_SW.TNR_FD_AA_THD2_S4;
  } else {
    rTNR_HW.TNR_FD_ADAPTIVE_ADJUSTMENT_0.bits.TNR_FD_AA_THD1 =
        rTNR_SW.TNR_FD_AA_THD1_S5;
    rTNR_HW.TNR_FD_ADAPTIVE_ADJUSTMENT_1.bits.TNR_FD_AA_THD2 =
        rTNR_SW.TNR_FD_AA_THD2_S5;
  }
  // Slope
  int TNR_FD_AA_SLOPE_TEMP =
      MAX(rTNR_HW.TNR_FD_ADAPTIVE_ADJUSTMENT_1.bits.TNR_FD_AA_THD2 -
              rTNR_HW.TNR_FD_ADAPTIVE_ADJUSTMENT_0.bits.TNR_FD_AA_THD1,
          1);
  rTNR_HW.TNR_FD_ADAPTIVE_ADJUSTMENT_1.bits.TNR_FD_AA_SLOPE =
      CLIP(((rTNR_HW.TNR_FD_ADAPTIVE_ADJUSTMENT_0.bits.TNR_FD_AA_RATE_MAX -
             rTNR_HW.TNR_FD_ADAPTIVE_ADJUSTMENT_0.bits.TNR_FD_AA_RATE_MIN) *
                64 +
            (TNR_FD_AA_SLOPE_TEMP >> 1)) /
               TNR_FD_AA_SLOPE_TEMP,
           0, 4095);
  float FD_SLK_WEIGHT = static_cast<float>(rTNR_SW.TNR_FD_SLK_WEIGHT) / 64.0;
  float FD_SLK_RATE_INV =
      static_cast<float>(rTNR_SW.TNR_FD_SLK_RATE_INV) / 16.0;
  float FD_SLK_RATE =
      FD_SLK_WEIGHT / pow(FD_SLK_RATE_INV, static_cast<float>(scale_index));
  if (scale_index == 0)
    rTNR_HW.TNR_FD_ADAPTIVE_ADJUSTMENT_1.bits.TNR_FD_SLK_MAX =
        CLIP(static_cast<int>(rTNR_SW.TNR_FD_THD0 * FD_SLK_RATE + 0.5), 0, 255);
  else if (scale_index == 1)
    rTNR_HW.TNR_FD_ADAPTIVE_ADJUSTMENT_1.bits.TNR_FD_SLK_MAX =
        CLIP(static_cast<int>(rTNR_SW.TNR_FD_THD1 * FD_SLK_RATE + 0.5), 0, 255);
  else if (scale_index == 2)
    rTNR_HW.TNR_FD_ADAPTIVE_ADJUSTMENT_1.bits.TNR_FD_SLK_MAX =
        CLIP(static_cast<int>(rTNR_SW.TNR_FD_THD2 * FD_SLK_RATE + 0.5), 0, 255);
  else if (scale_index == 3)
    rTNR_HW.TNR_FD_ADAPTIVE_ADJUSTMENT_1.bits.TNR_FD_SLK_MAX =
        CLIP(static_cast<int>(rTNR_SW.TNR_FD_THD3 * FD_SLK_RATE + 0.5), 0, 255);
  else if (scale_index == 4)
    rTNR_HW.TNR_FD_ADAPTIVE_ADJUSTMENT_1.bits.TNR_FD_SLK_MAX =
        CLIP(static_cast<int>(rTNR_SW.TNR_FD_THD4 * FD_SLK_RATE + 0.5), 0, 255);
  else
    rTNR_HW.TNR_FD_ADAPTIVE_ADJUSTMENT_1.bits.TNR_FD_SLK_MAX =
        CLIP(static_cast<int>(rTNR_SW.TNR_FD_THD5 * FD_SLK_RATE + 0.5), 0, 255);

  // Gradient difference
  rTNR_HW.TNR_GRADIENT_DIFFERENCE1.bits.TNR_GD_UV_RATE =
      CLIP(rTNR_SW.TNR_GD_UV_RATE, 0, 127);
  if (scale_index == 0)
    rTNR_HW.TNR_GRADIENT_DIFFERENCE0.bits.TNR_GD_SLOPE =
        CLIP(rTNR_SW.TNR_GD_SLOPE0, 0, 63);
  else if (scale_index == 1)
    rTNR_HW.TNR_GRADIENT_DIFFERENCE0.bits.TNR_GD_SLOPE =
        CLIP(rTNR_SW.TNR_GD_SLOPE1, 0, 63);
  else if (scale_index == 2)
    rTNR_HW.TNR_GRADIENT_DIFFERENCE0.bits.TNR_GD_SLOPE =
        CLIP(rTNR_SW.TNR_GD_SLOPE2, 0, 63);
  else if (scale_index == 3)
    rTNR_HW.TNR_GRADIENT_DIFFERENCE0.bits.TNR_GD_SLOPE =
        CLIP(rTNR_SW.TNR_GD_SLOPE3, 0, 63);
  else if (scale_index == 4)
    rTNR_HW.TNR_GRADIENT_DIFFERENCE0.bits.TNR_GD_SLOPE =
        CLIP(rTNR_SW.TNR_GD_SLOPE4, 0, 63);
  else
    rTNR_HW.TNR_GRADIENT_DIFFERENCE0.bits.TNR_GD_SLOPE =
        CLIP(rTNR_SW.TNR_GD_SLOPE5, 0, 63);
  if (scale_index == 0)
    rTNR_HW.TNR_GRADIENT_DIFFERENCE0.bits.TNR_GD_INTE_DEGR =
        CLIP(rTNR_SW.TNR_GD_THD0 * rTNR_SW.TNR_GD_DEGRA_RATE, 0, 16383);
  else if (scale_index == 1)
    rTNR_HW.TNR_GRADIENT_DIFFERENCE0.bits.TNR_GD_INTE_DEGR =
        CLIP(rTNR_SW.TNR_GD_THD1 * rTNR_SW.TNR_GD_DEGRA_RATE, 0, 16383);
  else if (scale_index == 2)
    rTNR_HW.TNR_GRADIENT_DIFFERENCE0.bits.TNR_GD_INTE_DEGR =
        CLIP(rTNR_SW.TNR_GD_THD2 * rTNR_SW.TNR_GD_DEGRA_RATE, 0, 16383);
  else if (scale_index == 3)
    rTNR_HW.TNR_GRADIENT_DIFFERENCE0.bits.TNR_GD_INTE_DEGR =
        CLIP(rTNR_SW.TNR_GD_THD3 * rTNR_SW.TNR_GD_DEGRA_RATE, 0, 16383);
  else if (scale_index == 4)
    rTNR_HW.TNR_GRADIENT_DIFFERENCE0.bits.TNR_GD_INTE_DEGR =
        CLIP(rTNR_SW.TNR_GD_THD4 * rTNR_SW.TNR_GD_DEGRA_RATE, 0, 16383);
  else
    rTNR_HW.TNR_GRADIENT_DIFFERENCE0.bits.TNR_GD_INTE_DEGR =
        CLIP(rTNR_SW.TNR_GD_THD5 * rTNR_SW.TNR_GD_DEGRA_RATE, 0, 16383);
  rTNR_HW.TNR_GD_EDGE_CENTER.bits.TNR_GD_EDGE_CENTER_EN =
      rTNR_SW.TNR_GD_EDGE_CENTER_EN;
  rTNR_HW.TNR_MR_GD_0.bits.TNR_MR_GD_EN = rTNR_SW.TNR_MR_GD_EN;
  rTNR_HW.TNR_MR_GD_0.bits.TNR_MR_GD_UV_R5 = rTNR_SW.TNR_MR_GD_UV_R5;
  rTNR_HW.TNR_MR_GD_0.bits.TNR_MR_GD_UV_R7 = rTNR_SW.TNR_MR_GD_UV_R7;
  rTNR_HW.TNR_MR_GD_0.bits.TNR_MR_GD_UV_R9 = rTNR_SW.TNR_MR_GD_UV_R9;
  rTNR_HW.TNR_MR_GD_1.bits.TNR_MR_GD_COEF0 = rTNR_SW.TNR_MR_GD_COEF0;
  rTNR_HW.TNR_MR_GD_1.bits.TNR_MR_GD_COEF1 = rTNR_SW.TNR_MR_GD_COEF1;
  rTNR_HW.TNR_MR_GD_1.bits.TNR_MR_GD_COEF2 = rTNR_SW.TNR_MR_GD_COEF2;
  rTNR_HW.TNR_MR_GD_1.bits.TNR_MR_GD_COEF3 = rTNR_SW.TNR_MR_GD_COEF3;
  rTNR_HW.TNR_GD_MMM_0.bits.TNR_GD_MMM_EN = rTNR_SW.TNR_GD_MMM_EN;
  rTNR_HW.TNR_GD_MMM_1.bits.TNR_GD_MMM_H_EN = 0;
  rTNR_HW.TNR_GD_MMM_1.bits.TNR_GD_MMM_RATE = rTNR_SW.TNR_GD_MMM_RATE;
  rTNR_HW.TNR_GD_MMM_1.bits.TNR_GD_MMM_THDC = rTNR_SW.TNR_GD_MMM_THDC;
  rTNR_HW.TNR_GD_MMM_1.bits.TNR_GD_MMM_ECRT = rTNR_SW.TNR_GD_MMM_ECRT;
  // Difference smoothing
  float GD_FILTER_STD;
  if (rTNR_SW.TNR_GD_VAR == 0) {
    if (scale_index == 0)
      GD_FILTER_STD =
          CLIP(sqrt(static_cast<float>(rTNR_SW.TNR_GD_VAR0)), 0, 255);
    else if (scale_index == 1)
      GD_FILTER_STD =
          CLIP(sqrt(static_cast<float>(rTNR_SW.TNR_GD_VAR1)), 0, 255);
    else if (scale_index == 2)
      GD_FILTER_STD =
          CLIP(sqrt(static_cast<float>(rTNR_SW.TNR_GD_VAR2)), 0, 255);
    else if (scale_index == 3)
      GD_FILTER_STD =
          CLIP(sqrt(static_cast<float>(rTNR_SW.TNR_GD_VAR3)), 0, 255);
    else if (scale_index == 4)
      GD_FILTER_STD =
          CLIP(sqrt(static_cast<float>(rTNR_SW.TNR_GD_VAR4)), 0, 255);
    else
      GD_FILTER_STD =
          CLIP(sqrt(static_cast<float>(rTNR_SW.TNR_GD_VAR5)), 0, 255);
  } else {
    GD_FILTER_STD = MAX(sqrt(static_cast<float>(rTNR_SW.TNR_GD_VAR) /
                             pow(2.0, static_cast<float>(scale_index))),
                        1);
  }
  rTNR_HW.TNR_GRADIENT_DIFFERENCE1.bits.TNR_GD_FILTER_STD =
      CLIP(static_cast<int>(GD_FILTER_STD + 0.5), 0, 255);
  float GDS_THDS[4] = {static_cast<float>(GD_FILTER_STD * 0.15),
                       static_cast<float>(GD_FILTER_STD * 1.0),
                       static_cast<float>(GD_FILTER_STD * 2.0),
                       static_cast<float>(GD_FILTER_STD * 2.5)};
  float GDS_WGTS[4] = {15, 15 * 0.6, 15 * 0.14, 0};
  float GDS_SLOPS[4] = {
      (GDS_WGTS[0] - GDS_WGTS[1]) / MAX(GDS_THDS[1] - GDS_THDS[0], 1) * 64,
      (GDS_WGTS[1] - GDS_WGTS[2]) / MAX(GDS_THDS[2] - GDS_THDS[1], 1) * 64,
      (GDS_WGTS[2] - GDS_WGTS[3]) / MAX(GDS_THDS[3] - GDS_THDS[2], 1) * 64};
  rTNR_HW.TNR_GRADIENT_SMOOTH_THD0.bits.TNR_GDS_THD0 =
      CLIP(static_cast<int>(GDS_THDS[0] + 0.5), 0, 1023);
  rTNR_HW.TNR_GRADIENT_SMOOTH_THD0.bits.TNR_GDS_THD1 =
      CLIP(static_cast<int>(GDS_THDS[1] + 0.5), 0, 1023);
  rTNR_HW.TNR_GRADIENT_SMOOTH_THD1.bits.TNR_GDS_THD2 =
      CLIP(static_cast<int>(GDS_THDS[2] + 0.5), 0, 1023);
  rTNR_HW.TNR_GRADIENT_SMOOTH_THD1.bits.TNR_GDS_THD3 =
      CLIP(static_cast<int>(GDS_THDS[3] + 0.5), 0, 1023);
  rTNR_HW.TNR_GRADIENT_SMOOTH_WGT0.bits.TNR_GDS_WGT0 =
      CLIP(static_cast<int>(GDS_WGTS[0] + 0.5), 0, 15);
  rTNR_HW.TNR_GRADIENT_SMOOTH_WGT0.bits.TNR_GDS_WGT1 =
      CLIP(static_cast<int>(GDS_WGTS[1] + 0.5), 0, 15);
  rTNR_HW.TNR_GRADIENT_SMOOTH_WGT0.bits.TNR_GDS_WGT2 =
      CLIP(static_cast<int>(GDS_WGTS[2] + 0.5), 0, 15);
  rTNR_HW.TNR_GRADIENT_SMOOTH_WGT0.bits.TNR_GDS_WGT3 =
      CLIP(static_cast<int>(GDS_WGTS[3] + 0.5), 0, 15);
  rTNR_HW.TNR_GRADIENT_SMOOTH_SLP0.bits.TNR_GDS_WGT1_SLOPE =
      CLIP(static_cast<int>(GDS_SLOPS[0] + 0.5), 0, 1023);
  rTNR_HW.TNR_GRADIENT_SMOOTH_SLP0.bits.TNR_GDS_WGT2_SLOPE =
      CLIP(static_cast<int>(GDS_SLOPS[1] + 0.5), 0, 1023);
  rTNR_HW.TNR_GRADIENT_SMOOTH_SLP0.bits.TNR_GDS_WGT3_SLOPE =
      CLIP(static_cast<int>(GDS_SLOPS[2] + 0.5), 0, 1023);
  // Gradient calculation
  rTNR_HW.TNR_GD_ADAPTIVE_ADJUSTMENT_1.bits.TNR_GD_4DIR_EN =
      rTNR_SW.TNR_GD_4DIR_EN;
  rTNR_HW.TNR_GD_ADAPTIVE_ADJUSTMENT_1.bits.TNR_GD_4DIR_RATE =
      rTNR_SW.TNR_GD_4DIR_RATE;
  rTNR_HW.TNR_GD_SMOOTHING.bits.TNR_GDS_RANGE = rTNR_SW.TNR_GDS_RANGE;

  // Gradient adaptive adjustment
  rTNR_HW.TNR_GD_ADAPTIVE_ADJUSTMENT_0.bits.TNR_GD_AA_EN = rTNR_SW.TNR_GD_AA_EN;
  rTNR_HW.TNR_GD_ADAPTIVE_ADJUSTMENT_0.bits.TNR_GD_AA_RATE_MIN =
      rTNR_SW.TNR_GD_AA_RATE_MIN;
  rTNR_HW.TNR_GD_ADAPTIVE_ADJUSTMENT_0.bits.TNR_GD_AA_RATE_MAX =
      rTNR_SW.TNR_GD_AA_RATE_MAX;
  if (scale_index == 0) {
    rTNR_HW.TNR_GD_ADAPTIVE_ADJUSTMENT_0.bits.TNR_GD_AA_THD1 =
        rTNR_SW.TNR_GD_AA_THD1_S0;
    rTNR_HW.TNR_GD_ADAPTIVE_ADJUSTMENT_1.bits.TNR_GD_AA_THD2 =
        rTNR_SW.TNR_GD_AA_THD2_S0;
  } else if (scale_index == 1) {
    rTNR_HW.TNR_GD_ADAPTIVE_ADJUSTMENT_0.bits.TNR_GD_AA_THD1 =
        rTNR_SW.TNR_GD_AA_THD1_S1;
    rTNR_HW.TNR_GD_ADAPTIVE_ADJUSTMENT_1.bits.TNR_GD_AA_THD2 =
        rTNR_SW.TNR_GD_AA_THD2_S1;
  } else if (scale_index == 2) {
    rTNR_HW.TNR_GD_ADAPTIVE_ADJUSTMENT_0.bits.TNR_GD_AA_THD1 =
        rTNR_SW.TNR_GD_AA_THD1_S2;
    rTNR_HW.TNR_GD_ADAPTIVE_ADJUSTMENT_1.bits.TNR_GD_AA_THD2 =
        rTNR_SW.TNR_GD_AA_THD2_S2;
  } else if (scale_index == 3) {
    rTNR_HW.TNR_GD_ADAPTIVE_ADJUSTMENT_0.bits.TNR_GD_AA_THD1 =
        rTNR_SW.TNR_GD_AA_THD1_S3;
    rTNR_HW.TNR_GD_ADAPTIVE_ADJUSTMENT_1.bits.TNR_GD_AA_THD2 =
        rTNR_SW.TNR_GD_AA_THD2_S3;
  } else if (scale_index == 4) {
    rTNR_HW.TNR_GD_ADAPTIVE_ADJUSTMENT_0.bits.TNR_GD_AA_THD1 =
        rTNR_SW.TNR_GD_AA_THD1_S4;
    rTNR_HW.TNR_GD_ADAPTIVE_ADJUSTMENT_1.bits.TNR_GD_AA_THD2 =
        rTNR_SW.TNR_GD_AA_THD2_S4;
  } else {
    rTNR_HW.TNR_GD_ADAPTIVE_ADJUSTMENT_0.bits.TNR_GD_AA_THD1 =
        rTNR_SW.TNR_GD_AA_THD1_S5;
    rTNR_HW.TNR_GD_ADAPTIVE_ADJUSTMENT_1.bits.TNR_GD_AA_THD2 =
        rTNR_SW.TNR_GD_AA_THD2_S5;
  }
  // Slope
  int TNR_GD_AA_SLOPE_TEMP =
      MAX(rTNR_HW.TNR_GD_ADAPTIVE_ADJUSTMENT_1.bits.TNR_GD_AA_THD2 -
              rTNR_HW.TNR_GD_ADAPTIVE_ADJUSTMENT_0.bits.TNR_GD_AA_THD1,
          1);
  rTNR_HW.TNR_GD_ADAPTIVE_ADJUSTMENT_2.bits.TNR_GD_AA_SLOPE = CLIP(
      (64 * (rTNR_HW.TNR_GD_ADAPTIVE_ADJUSTMENT_0.bits.TNR_GD_AA_RATE_MAX -
             rTNR_HW.TNR_GD_ADAPTIVE_ADJUSTMENT_0.bits.TNR_GD_AA_RATE_MIN) +
       (TNR_GD_AA_SLOPE_TEMP >> 1)) /
          TNR_GD_AA_SLOPE_TEMP,
      0, 4095);
  float GD_SLK_WEIGHT = static_cast<float>(rTNR_SW.TNR_GD_SLK_WEIGHT) / 64.0;
  float GD_SLK_RATE_INV =
      static_cast<float>(rTNR_SW.TNR_GD_SLK_RATE_INV) / 16.0;
  float GD_SLK_RATE =
      GD_SLK_WEIGHT / pow(GD_SLK_RATE_INV, static_cast<float>(scale_index));
  if (scale_index == 0) {
    rTNR_HW.TNR_GD_ADAPTIVE_ADJUSTMENT_1.bits.TNR_GD_SLK_MAX =
        CLIP(static_cast<int>(rTNR_SW.TNR_GD_THD0 * GD_SLK_RATE + 0.5), 0, 255);
  } else if (scale_index == 1) {
    rTNR_HW.TNR_GD_ADAPTIVE_ADJUSTMENT_1.bits.TNR_GD_SLK_MAX =
        CLIP(static_cast<int>(rTNR_SW.TNR_GD_THD1 * GD_SLK_RATE + 0.5), 0, 255);
  } else if (scale_index == 2) {
    rTNR_HW.TNR_GD_ADAPTIVE_ADJUSTMENT_1.bits.TNR_GD_SLK_MAX =
        CLIP(static_cast<int>(rTNR_SW.TNR_GD_THD2 * GD_SLK_RATE + 0.5), 0, 255);
  } else if (scale_index == 3) {
    rTNR_HW.TNR_GD_ADAPTIVE_ADJUSTMENT_1.bits.TNR_GD_SLK_MAX =
        CLIP(static_cast<int>(rTNR_SW.TNR_GD_THD3 * GD_SLK_RATE + 0.5), 0, 255);
  } else if (scale_index == 4) {
    rTNR_HW.TNR_GD_ADAPTIVE_ADJUSTMENT_1.bits.TNR_GD_SLK_MAX =
        CLIP(static_cast<int>(rTNR_SW.TNR_GD_THD4 * GD_SLK_RATE + 0.5), 0, 255);
  } else {
    rTNR_HW.TNR_GD_ADAPTIVE_ADJUSTMENT_1.bits.TNR_GD_SLK_MAX =
        CLIP(static_cast<int>(rTNR_SW.TNR_GD_THD5 * GD_SLK_RATE + 0.5), 0, 255);
  }

  // Mean difference
  rTNR_HW.TNR_MEAN_DIFFERENCE1.bits.TNR_MD_UV_RATE =
      CLIP(rTNR_SW.TNR_MD_UV_RATE, 0, 127);
  if (scale_index == 0) {
    rTNR_HW.TNR_MEAN_DIFFERENCE0.bits.TNR_MD_SLOPE =
        CLIP(rTNR_SW.TNR_MD_SLOPE0, 0, 255);
  } else if (scale_index == 1) {
    rTNR_HW.TNR_MEAN_DIFFERENCE0.bits.TNR_MD_SLOPE =
        CLIP(rTNR_SW.TNR_MD_SLOPE1, 0, 255);
  } else if (scale_index == 2) {
    rTNR_HW.TNR_MEAN_DIFFERENCE0.bits.TNR_MD_SLOPE =
        CLIP(rTNR_SW.TNR_MD_SLOPE2, 0, 255);
  } else if (scale_index == 3) {
    rTNR_HW.TNR_MEAN_DIFFERENCE0.bits.TNR_MD_SLOPE =
        CLIP(rTNR_SW.TNR_MD_SLOPE3, 0, 255);
  } else if (scale_index == 4) {
    rTNR_HW.TNR_MEAN_DIFFERENCE0.bits.TNR_MD_SLOPE =
        CLIP(rTNR_SW.TNR_MD_SLOPE4, 0, 255);
  } else {
    rTNR_HW.TNR_MEAN_DIFFERENCE0.bits.TNR_MD_SLOPE =
        CLIP(rTNR_SW.TNR_MD_SLOPE5, 0, 255);
  }
  if (scale_index == 0) {
    rTNR_HW.TNR_MEAN_DIFFERENCE0.bits.TNR_MD_INTE_DEGR =
        CLIP(rTNR_SW.TNR_MD_THD0 * rTNR_SW.TNR_MD_DEGRA_RATE, 0, 16383);
  } else if (scale_index == 1) {
    rTNR_HW.TNR_MEAN_DIFFERENCE0.bits.TNR_MD_INTE_DEGR =
        CLIP(rTNR_SW.TNR_MD_THD1 * rTNR_SW.TNR_MD_DEGRA_RATE, 0, 16383);
  } else if (scale_index == 2) {
    rTNR_HW.TNR_MEAN_DIFFERENCE0.bits.TNR_MD_INTE_DEGR =
        CLIP(rTNR_SW.TNR_MD_THD2 * rTNR_SW.TNR_MD_DEGRA_RATE, 0, 16383);
  } else if (scale_index == 3) {
    rTNR_HW.TNR_MEAN_DIFFERENCE0.bits.TNR_MD_INTE_DEGR =
        CLIP(rTNR_SW.TNR_MD_THD3 * rTNR_SW.TNR_MD_DEGRA_RATE, 0, 16383);
  } else if (scale_index == 4) {
    rTNR_HW.TNR_MEAN_DIFFERENCE0.bits.TNR_MD_INTE_DEGR =
        CLIP(rTNR_SW.TNR_MD_THD4 * rTNR_SW.TNR_MD_DEGRA_RATE, 0, 16383);
  } else {
    rTNR_HW.TNR_MEAN_DIFFERENCE0.bits.TNR_MD_INTE_DEGR =
        CLIP(rTNR_SW.TNR_MD_THD5 * rTNR_SW.TNR_MD_DEGRA_RATE, 0, 16383);
  }
  // Difference smoothing
  float MD_FILTER_STD;
  if (rTNR_SW.TNR_MD_VAR == 0) {
    if (scale_index == 0) {
      MD_FILTER_STD =
          CLIP(sqrt(static_cast<float>(rTNR_SW.TNR_MD_VAR0)), 0, 127);
    } else if (scale_index == 1) {
      MD_FILTER_STD =
          CLIP(sqrt(static_cast<float>(rTNR_SW.TNR_MD_VAR1)), 0, 127);
    } else if (scale_index == 2) {
      MD_FILTER_STD =
          CLIP(sqrt(static_cast<float>(rTNR_SW.TNR_MD_VAR2)), 0, 127);
    } else if (scale_index == 3) {
      MD_FILTER_STD =
          CLIP(sqrt(static_cast<float>(rTNR_SW.TNR_MD_VAR3)), 0, 127);
    } else if (scale_index == 4) {
      MD_FILTER_STD =
          CLIP(sqrt(static_cast<float>(rTNR_SW.TNR_MD_VAR4)), 0, 127);
    } else {
      MD_FILTER_STD =
          CLIP(sqrt(static_cast<float>(rTNR_SW.TNR_MD_VAR5)), 0, 127);
    }
  } else {
    MD_FILTER_STD = MAX(sqrt(static_cast<float>(rTNR_SW.TNR_MD_VAR) /
                             pow(2.0, static_cast<float>(scale_index))),
                        1);
  }
  rTNR_HW.TNR_MEAN_DIFFERENCE1.bits.TNR_MD_FILTER_STD =
      CLIP(static_cast<int>(MD_FILTER_STD), 0, 127);
  float MDS_THDS[4] = {static_cast<float>(MD_FILTER_STD * 0.15),
                       static_cast<float>(MD_FILTER_STD * 1.0),
                       static_cast<float>(MD_FILTER_STD * 2.0),
                       static_cast<float>(MD_FILTER_STD * 2.5)};
  float MDS_WGTS[4] = {15, 15 * 0.6, 15 * 0.14, 0};
  float MDS_SLOPS[3] = {
      (MDS_WGTS[0] - MDS_WGTS[1]) / MAX(MDS_THDS[1] - MDS_THDS[0], 1) * 16,
      (MDS_WGTS[1] - MDS_WGTS[2]) / MAX(MDS_THDS[2] - MDS_THDS[1], 1) * 16,
      (MDS_WGTS[2] - MDS_WGTS[3]) / MAX(MDS_THDS[3] - MDS_THDS[2], 1) * 16};
  rTNR_HW.TNR_MEAN_SMOOTH_THD0.bits.TNR_MDS_THD0 =
      CLIP(static_cast<int>(MDS_THDS[0] + 0.5), 0, 127);
  rTNR_HW.TNR_MEAN_SMOOTH_THD0.bits.TNR_MDS_THD1 =
      CLIP(static_cast<int>(MDS_THDS[1] + 0.5), 0, 127);
  rTNR_HW.TNR_MEAN_SMOOTH_THD1.bits.TNR_MDS_THD2 =
      CLIP(static_cast<int>(MDS_THDS[2] + 0.5), 0, 127);
  rTNR_HW.TNR_MEAN_SMOOTH_THD1.bits.TNR_MDS_THD3 =
      CLIP(static_cast<int>(MDS_THDS[3] + 0.5), 0, 127);
  rTNR_HW.TNR_MEAN_SMOOTH_WGT0.bits.TNR_MDS_WGT0 =
      CLIP(static_cast<int>(MDS_WGTS[0] + 0.5), 0, 15);
  rTNR_HW.TNR_MEAN_SMOOTH_WGT0.bits.TNR_MDS_WGT1 =
      CLIP(static_cast<int>(MDS_WGTS[1] + 0.5), 0, 15);
  rTNR_HW.TNR_MEAN_SMOOTH_WGT0.bits.TNR_MDS_WGT2 =
      CLIP(static_cast<int>(MDS_WGTS[2] + 0.5), 0, 15);
  rTNR_HW.TNR_MEAN_SMOOTH_WGT0.bits.TNR_MDS_WGT3 =
      CLIP(static_cast<int>(MDS_WGTS[3] + 0.5), 0, 15);
  rTNR_HW.TNR_MEAN_SMOOTH_SLP0.bits.TNR_MDS_WGT1_SLOPE =
      CLIP(static_cast<int>(MDS_SLOPS[0] + 0.5), 0, 255);
  rTNR_HW.TNR_MEAN_SMOOTH_SLP0.bits.TNR_MDS_WGT2_SLOPE =
      CLIP(static_cast<int>(MDS_SLOPS[1] + 0.5), 0, 255);
  rTNR_HW.TNR_MEAN_SMOOTH_SLP0.bits.TNR_MDS_WGT3_SLOPE =
      CLIP(static_cast<int>(MDS_SLOPS[2] + 0.5), 0, 255);
  rTNR_HW.TNR_MD_SMOOTHING.bits.TNR_MDS_RANGE = rTNR_SW.TNR_MDS_RANGE;

  // Difference smoothing
  rTNR_HW.TNR_SMOOTH_DIST.bits.TNR_GD_SM_DIST_EN = rTNR_SW.TNR_SM_DIST_EN;
  rTNR_HW.TNR_SMOOTH_DIST.bits.TNR_MD_SM_DIST_EN = rTNR_SW.TNR_SM_DIST_EN;
  rTNR_HW.TNR_SMOOTH_DIST.bits.TNR_RD_SM_DIST_EN = rTNR_SW.TNR_SM_DIST_EN;
  rTNR_HW.TNR_SMOOTH_DIST_GD0.bits.TNR_GD_SM_DIST0 = 2;
  rTNR_HW.TNR_SMOOTH_DIST_GD0.bits.TNR_GD_SM_DIST1 = 9;
  rTNR_HW.TNR_SMOOTH_DIST_GD1.bits.TNR_GD_SM_DIST2 = 15;
  rTNR_HW.TNR_SMOOTH_DIST_GD1.bits.TNR_GD_SM_DIST3 = 9;
  rTNR_HW.TNR_SMOOTH_DIST_GD2.bits.TNR_GD_SM_DIST4 = 2;
  rTNR_HW.TNR_SMOOTH_DIST_MD0.bits.TNR_MD_SM_DIST0 = 2;
  rTNR_HW.TNR_SMOOTH_DIST_MD0.bits.TNR_MD_SM_DIST1 = 9;
  rTNR_HW.TNR_SMOOTH_DIST_MD1.bits.TNR_MD_SM_DIST2 = 15;
  rTNR_HW.TNR_SMOOTH_DIST_MD1.bits.TNR_MD_SM_DIST3 = 9;
  rTNR_HW.TNR_SMOOTH_DIST_MD2.bits.TNR_MD_SM_DIST4 = 2;
  rTNR_HW.TNR_SMOOTH_DIST_RD0.bits.TNR_RD_SM_DIST0 = 2;
  rTNR_HW.TNR_SMOOTH_DIST_RD0.bits.TNR_RD_SM_DIST1 = 5;
  rTNR_HW.TNR_SMOOTH_DIST_RD0.bits.TNR_RD_SM_DIST2 = 9;
  rTNR_HW.TNR_SMOOTH_DIST_RD1.bits.TNR_RD_SM_DIST3 = 13;
  rTNR_HW.TNR_SMOOTH_DIST_RD1.bits.TNR_RD_SM_DIST4 = 15;
  rTNR_HW.TNR_SMOOTH_DIST_RD1.bits.TNR_RD_SM_DIST5 = 13;
  rTNR_HW.TNR_SMOOTH_DIST_RD2.bits.TNR_RD_SM_DIST6 = 9;
  rTNR_HW.TNR_SMOOTH_DIST_RD2.bits.TNR_RD_SM_DIST7 = 5;
  rTNR_HW.TNR_SMOOTH_DIST_RD2.bits.TNR_RD_SM_DIST8 = 2;

  // Mean prior
  rTNR_HW.TNR_MD_ADAPTIVE_ADJUSTMENT_2.bits.TNR_MD_PR_RATE_DFT =
      rTNR_SW.TNR_MD_PR_RATE_DFT >> scale_index;
  rTNR_HW.TNR_MD_ADAPTIVE_ADJUSTMENT_2.bits.TNR_MD_AVG_WT =
      rTNR_SW.TNR_MD_AVG_WT;
  rTNR_HW.TNR_MD_ADAPTIVE_ADJUSTMENT_3.bits.TNR_MD_AVG_THD =
      rTNR_SW.TNR_MD_AVG_THD;
  rTNR_HW.TNR_MD_ADAPTIVE_ADJUSTMENT_3.bits.TNR_MD_AVG_MAX =
      rTNR_SW.TNR_MD_AVG_MAX;

  // Mean adaptive adjustment
  rTNR_HW.TNR_MD_ADAPTIVE_ADJUSTMENT_0.bits.TNR_MD_AA_EN = rTNR_SW.TNR_MD_AA_EN;
  rTNR_HW.TNR_MD_ADAPTIVE_ADJUSTMENT_0.bits.TNR_MD_AA_RATE_MIN =
      rTNR_SW.TNR_MD_AA_RATE_MIN;
  rTNR_HW.TNR_MD_ADAPTIVE_ADJUSTMENT_0.bits.TNR_MD_AA_RATE_MAX =
      rTNR_SW.TNR_MD_AA_RATE_MAX;
  if (scale_index == 0) {
    rTNR_HW.TNR_MD_ADAPTIVE_ADJUSTMENT_0.bits.TNR_MD_AA_THD1 =
        rTNR_SW.TNR_MD_AA_THD1_S0;
    rTNR_HW.TNR_MD_ADAPTIVE_ADJUSTMENT_1.bits.TNR_MD_AA_THD2 =
        rTNR_SW.TNR_MD_AA_THD2_S0;
  } else if (scale_index == 1) {
    rTNR_HW.TNR_MD_ADAPTIVE_ADJUSTMENT_0.bits.TNR_MD_AA_THD1 =
        rTNR_SW.TNR_MD_AA_THD1_S1;
    rTNR_HW.TNR_MD_ADAPTIVE_ADJUSTMENT_1.bits.TNR_MD_AA_THD2 =
        rTNR_SW.TNR_MD_AA_THD2_S1;
  } else if (scale_index == 2) {
    rTNR_HW.TNR_MD_ADAPTIVE_ADJUSTMENT_0.bits.TNR_MD_AA_THD1 =
        rTNR_SW.TNR_MD_AA_THD1_S2;
    rTNR_HW.TNR_MD_ADAPTIVE_ADJUSTMENT_1.bits.TNR_MD_AA_THD2 =
        rTNR_SW.TNR_MD_AA_THD2_S2;
  } else if (scale_index == 3) {
    rTNR_HW.TNR_MD_ADAPTIVE_ADJUSTMENT_0.bits.TNR_MD_AA_THD1 =
        rTNR_SW.TNR_MD_AA_THD1_S3;
    rTNR_HW.TNR_MD_ADAPTIVE_ADJUSTMENT_1.bits.TNR_MD_AA_THD2 =
        rTNR_SW.TNR_MD_AA_THD2_S3;
  } else if (scale_index == 4) {
    rTNR_HW.TNR_MD_ADAPTIVE_ADJUSTMENT_0.bits.TNR_MD_AA_THD1 =
        rTNR_SW.TNR_MD_AA_THD1_S4;
    rTNR_HW.TNR_MD_ADAPTIVE_ADJUSTMENT_1.bits.TNR_MD_AA_THD2 =
        rTNR_SW.TNR_MD_AA_THD2_S4;
  } else {
    rTNR_HW.TNR_MD_ADAPTIVE_ADJUSTMENT_0.bits.TNR_MD_AA_THD1 =
        rTNR_SW.TNR_MD_AA_THD1_S5;
    rTNR_HW.TNR_MD_ADAPTIVE_ADJUSTMENT_1.bits.TNR_MD_AA_THD2 =
        rTNR_SW.TNR_MD_AA_THD2_S5;
  }
  // Slope
  int TNR_MD_AA_SLOPE_TEMP =
      MAX(rTNR_HW.TNR_MD_ADAPTIVE_ADJUSTMENT_1.bits.TNR_MD_AA_THD2 -
              rTNR_HW.TNR_MD_ADAPTIVE_ADJUSTMENT_0.bits.TNR_MD_AA_THD1,
          1);
  rTNR_HW.TNR_MD_ADAPTIVE_ADJUSTMENT_1.bits.TNR_MD_AA_SLOPE = CLIP(
      (64 * (rTNR_HW.TNR_MD_ADAPTIVE_ADJUSTMENT_0.bits.TNR_MD_AA_RATE_MAX -
             rTNR_HW.TNR_MD_ADAPTIVE_ADJUSTMENT_0.bits.TNR_MD_AA_RATE_MIN) +
       (TNR_MD_AA_SLOPE_TEMP >> 1)) /
          TNR_MD_AA_SLOPE_TEMP,
      0, 4095);
  float MD_SLK_WEIGHT = static_cast<float>(rTNR_SW.TNR_MD_SLK_WEIGHT) / 64.0;
  float MD_SLK_RATE_INV =
      static_cast<float>(rTNR_SW.TNR_MD_SLK_RATE_INV) / 16.0;
  float MD_SLK_RATE =
      MD_SLK_WEIGHT / pow(MD_SLK_RATE_INV, static_cast<float>(scale_index));
  if (scale_index == 0)
    rTNR_HW.TNR_MD_ADAPTIVE_ADJUSTMENT_1.bits.TNR_MD_SLK_MAX =
        CLIP(static_cast<int>(rTNR_SW.TNR_MD_THD0 * MD_SLK_RATE + 0.5), 0, 255);
  else if (scale_index == 1)
    rTNR_HW.TNR_MD_ADAPTIVE_ADJUSTMENT_1.bits.TNR_MD_SLK_MAX =
        CLIP(static_cast<int>(rTNR_SW.TNR_MD_THD1 * MD_SLK_RATE + 0.5), 0, 255);
  else if (scale_index == 2)
    rTNR_HW.TNR_MD_ADAPTIVE_ADJUSTMENT_1.bits.TNR_MD_SLK_MAX =
        CLIP(static_cast<int>(rTNR_SW.TNR_MD_THD2 * MD_SLK_RATE + 0.5), 0, 255);
  else if (scale_index == 3)
    rTNR_HW.TNR_MD_ADAPTIVE_ADJUSTMENT_1.bits.TNR_MD_SLK_MAX =
        CLIP(static_cast<int>(rTNR_SW.TNR_MD_THD3 * MD_SLK_RATE + 0.5), 0, 255);
  else if (scale_index == 4)
    rTNR_HW.TNR_MD_ADAPTIVE_ADJUSTMENT_1.bits.TNR_MD_SLK_MAX =
        CLIP(static_cast<int>(rTNR_SW.TNR_MD_THD4 * MD_SLK_RATE + 0.5), 0, 255);
  else
    rTNR_HW.TNR_MD_ADAPTIVE_ADJUSTMENT_1.bits.TNR_MD_SLK_MAX =
        CLIP(static_cast<int>(rTNR_SW.TNR_MD_THD5 * MD_SLK_RATE + 0.5), 0, 255);

  // Residue calculation
  if (scale_index == 0)
    rTNR_HW.TNR_RESIDUE_DIFFERENCE0.bits.TNR_RD_LIMIT_RATE_INV = CLIP(
        (1024 + rTNR_SW.TNR_RD_LIMIT_RATE0 / 2) / rTNR_SW.TNR_RD_LIMIT_RATE0, 0,
        1023);
  else if (scale_index == 1)
    rTNR_HW.TNR_RESIDUE_DIFFERENCE0.bits.TNR_RD_LIMIT_RATE_INV = CLIP(
        (1024 + rTNR_SW.TNR_RD_LIMIT_RATE1 / 2) / rTNR_SW.TNR_RD_LIMIT_RATE1, 0,
        1023);
  else if (scale_index == 2)
    rTNR_HW.TNR_RESIDUE_DIFFERENCE0.bits.TNR_RD_LIMIT_RATE_INV = CLIP(
        (1024 + rTNR_SW.TNR_RD_LIMIT_RATE2 / 2) / rTNR_SW.TNR_RD_LIMIT_RATE2, 0,
        1023);
  else if (scale_index == 3)
    rTNR_HW.TNR_RESIDUE_DIFFERENCE0.bits.TNR_RD_LIMIT_RATE_INV = CLIP(
        (1024 + rTNR_SW.TNR_RD_LIMIT_RATE3 / 2) / rTNR_SW.TNR_RD_LIMIT_RATE3, 0,
        1023);
  else if (scale_index == 4)
    rTNR_HW.TNR_RESIDUE_DIFFERENCE0.bits.TNR_RD_LIMIT_RATE_INV = CLIP(
        (1024 + rTNR_SW.TNR_RD_LIMIT_RATE4 / 2) / rTNR_SW.TNR_RD_LIMIT_RATE4, 0,
        1023);
  else
    rTNR_HW.TNR_RESIDUE_DIFFERENCE0.bits.TNR_RD_LIMIT_RATE_INV = CLIP(
        (1024 + rTNR_SW.TNR_RD_LIMIT_RATE5 / 2) / rTNR_SW.TNR_RD_LIMIT_RATE5, 0,
        1023);
  if (scale_index == 0)
    rTNR_HW.TNR_RESIDUE_DIFFERENCE0.bits.TNR_RD_INTE_DEGR =
        CLIP(rTNR_SW.TNR_RD_THD0 * rTNR_SW.TNR_RD_DEGRA_RATE, 0, 16383);
  else if (scale_index == 1)
    rTNR_HW.TNR_RESIDUE_DIFFERENCE0.bits.TNR_RD_INTE_DEGR =
        CLIP(rTNR_SW.TNR_RD_THD1 * rTNR_SW.TNR_RD_DEGRA_RATE, 0, 16383);
  else if (scale_index == 2)
    rTNR_HW.TNR_RESIDUE_DIFFERENCE0.bits.TNR_RD_INTE_DEGR =
        CLIP(rTNR_SW.TNR_RD_THD2 * rTNR_SW.TNR_RD_DEGRA_RATE, 0, 16383);
  else if (scale_index == 3)
    rTNR_HW.TNR_RESIDUE_DIFFERENCE0.bits.TNR_RD_INTE_DEGR =
        CLIP(rTNR_SW.TNR_RD_THD3 * rTNR_SW.TNR_RD_DEGRA_RATE, 0, 16383);
  else if (scale_index == 4)
    rTNR_HW.TNR_RESIDUE_DIFFERENCE0.bits.TNR_RD_INTE_DEGR =
        CLIP(rTNR_SW.TNR_RD_THD4 * rTNR_SW.TNR_RD_DEGRA_RATE, 0, 16383);
  else
    rTNR_HW.TNR_RESIDUE_DIFFERENCE0.bits.TNR_RD_INTE_DEGR =
        CLIP(rTNR_SW.TNR_RD_THD5 * rTNR_SW.TNR_RD_DEGRA_RATE, 0, 16383);
  // Difference smoothing
  float RD_STD_Y;
  if (rTNR_SW.TNR_RD_VAR_Y == 0) {
    if (scale_index == 0) {
      RD_STD_Y = CLIP(sqrt(static_cast<float>(rTNR_SW.TNR_RD_Y_VAR0)), 0, 1023);
    } else if (scale_index == 1) {
      RD_STD_Y = CLIP(sqrt(static_cast<float>(rTNR_SW.TNR_RD_Y_VAR1)), 0, 1023);
    } else if (scale_index == 2) {
      RD_STD_Y = CLIP(sqrt(static_cast<float>(rTNR_SW.TNR_RD_Y_VAR2)), 0, 1023);
    } else if (scale_index == 3) {
      RD_STD_Y = CLIP(sqrt(static_cast<float>(rTNR_SW.TNR_RD_Y_VAR3)), 0, 1023);
    } else if (scale_index == 4) {
      RD_STD_Y = CLIP(sqrt(static_cast<float>(rTNR_SW.TNR_RD_Y_VAR4)), 0, 1023);
    } else {
      RD_STD_Y = CLIP(sqrt(static_cast<float>(rTNR_SW.TNR_RD_Y_VAR5)), 0, 1023);
    }
  } else {
    RD_STD_Y = MAX(sqrt(static_cast<float>(rTNR_SW.TNR_RD_VAR_Y) /
                        pow(2.0, static_cast<float>(scale_index))),
                   1);
  }
  float RD_STD_UV;
  if (rTNR_SW.TNR_RD_VAR_UV == 0) {
    if (scale_index == 0) {
      RD_STD_UV =
          CLIP(sqrt(static_cast<float>(rTNR_SW.TNR_RD_UV_VAR0)), 0, 1023);
    } else if (scale_index == 1) {
      RD_STD_UV =
          CLIP(sqrt(static_cast<float>(rTNR_SW.TNR_RD_UV_VAR1)), 0, 1023);
    } else if (scale_index == 2) {
      RD_STD_UV =
          CLIP(sqrt(static_cast<float>(rTNR_SW.TNR_RD_UV_VAR2)), 0, 1023);
    } else if (scale_index == 3) {
      RD_STD_UV =
          CLIP(sqrt(static_cast<float>(rTNR_SW.TNR_RD_UV_VAR3)), 0, 1023);
    } else if (scale_index == 4) {
      RD_STD_UV =
          CLIP(sqrt(static_cast<float>(rTNR_SW.TNR_RD_UV_VAR4)), 0, 1023);
    } else {
      RD_STD_UV =
          CLIP(sqrt(static_cast<float>(rTNR_SW.TNR_RD_UV_VAR5)), 0, 1023);
    }
  } else {
    RD_STD_UV = MAX(sqrt(static_cast<float>(rTNR_SW.TNR_RD_VAR_UV) /
                         pow(2.0, static_cast<float>(scale_index))),
                    1);
  }
  rTNR_HW.TNR_RESIDUE_DIFFERENCE1.bits.TNR_RD_STD_Y =
      CLIP(static_cast<int>(RD_STD_Y + 0.5), 0, 1023);
  rTNR_HW.TNR_RESIDUE_DIFFERENCE1.bits.TNR_RD_STD_UV =
      CLIP(static_cast<int>(RD_STD_UV + 0.5), 0, 1023);
  rTNR_HW.TNR_RESIDUE_DIFFERENCE2.bits.TNR_RD_UV_RATE =
      CLIP(rTNR_SW.TNR_RD_UV_RATE, 0, 127);
  float RDS_THDS_Y[4] = {
      static_cast<float>(RD_STD_Y * 0.15), static_cast<float>(RD_STD_Y * 1.0),
      static_cast<float>(RD_STD_Y * 2.0), static_cast<float>(RD_STD_Y * 2.5)};
  float RDS_WGTS_Y[4] = {7, 7 * 0.6, 7 * 0.14, 0};
  float RDS_SLOPS_Y[3] = {(RDS_WGTS_Y[0] - RDS_WGTS_Y[1]) /
                              MAX(RDS_THDS_Y[1] - RDS_THDS_Y[0], 1) * 64,
                          (RDS_WGTS_Y[1] - RDS_WGTS_Y[2]) /
                              MAX(RDS_THDS_Y[2] - RDS_THDS_Y[1], 1) * 64,
                          (RDS_WGTS_Y[2] - RDS_WGTS_Y[3]) /
                              MAX(RDS_THDS_Y[3] - RDS_THDS_Y[2], 1) * 64};
  float RDS_THDS_UV[4] = {
      static_cast<float>(RD_STD_UV * 0.15), static_cast<float>(RD_STD_UV * 1.0),
      static_cast<float>(RD_STD_UV * 2.0), static_cast<float>(RD_STD_UV * 2.5)};
  float RDS_WGTS_UV[4] = {7, 7 * 0.6, 7 * 0.14, 0};
  float RDS_SLOPS_UV[3] = {(RDS_WGTS_UV[0] - RDS_WGTS_UV[1]) /
                               MAX(RDS_THDS_UV[1] - RDS_THDS_UV[0], 1) * 64,
                           (RDS_WGTS_UV[1] - RDS_WGTS_UV[2]) /
                               MAX(RDS_THDS_UV[2] - RDS_THDS_UV[1], 1) * 64,
                           (RDS_WGTS_UV[2] - RDS_WGTS_UV[3]) /
                               MAX(RDS_THDS_UV[3] - RDS_THDS_UV[2], 1) * 64};
  rTNR_HW.TNR_RESI_Y_SMOOTH_THD0.bits.TNR_RDS_THD_Y0 =
      CLIP(static_cast<int>(RDS_THDS_Y[0] + 0.5), 0, 1023);
  rTNR_HW.TNR_RESI_Y_SMOOTH_THD0.bits.TNR_RDS_THD_Y1 =
      CLIP(static_cast<int>(RDS_THDS_Y[1] + 0.5), 0, 1023);
  rTNR_HW.TNR_RESI_Y_SMOOTH_THD1.bits.TNR_RDS_THD_Y2 =
      CLIP(static_cast<int>(RDS_THDS_Y[2] + 0.5), 0, 1023);
  rTNR_HW.TNR_RESI_Y_SMOOTH_THD1.bits.TNR_RDS_THD_Y3 =
      CLIP(static_cast<int>(RDS_THDS_Y[3] + 0.5), 0, 1023);
  rTNR_HW.TNR_RESI_Y_SMOOTH_WGT0.bits.TNR_RDS_WGT_Y0 =
      CLIP(static_cast<int>(RDS_WGTS_Y[0] + 0.5), 0, 7);
  rTNR_HW.TNR_RESI_Y_SMOOTH_WGT0.bits.TNR_RDS_WGT_Y1 =
      CLIP(static_cast<int>(RDS_WGTS_Y[1] + 0.5), 0, 7);
  rTNR_HW.TNR_RESI_Y_SMOOTH_WGT0.bits.TNR_RDS_WGT_Y2 =
      CLIP(static_cast<int>(RDS_WGTS_Y[2] + 0.5), 0, 7);
  rTNR_HW.TNR_RESI_Y_SMOOTH_WGT0.bits.TNR_RDS_WGT_Y3 =
      CLIP(static_cast<int>(RDS_WGTS_Y[3] + 0.5), 0, 7);
  rTNR_HW.TNR_RESI_Y_SMOOTH_SLP0.bits.TNR_RDS_WGT_Y1_SLOPE =
      CLIP(static_cast<int>(RDS_SLOPS_Y[0] + 0.5), 0, 511);
  rTNR_HW.TNR_RESI_Y_SMOOTH_SLP0.bits.TNR_RDS_WGT_Y2_SLOPE =
      CLIP(static_cast<int>(RDS_SLOPS_Y[1] + 0.5), 0, 511);
  rTNR_HW.TNR_RESI_Y_SMOOTH_SLP0.bits.TNR_RDS_WGT_Y3_SLOPE =
      CLIP(static_cast<int>(RDS_SLOPS_Y[2] + 0.5), 0, 511);
  rTNR_HW.TNR_RESI_UV_SMOOTH_THD0.bits.TNR_RDS_THD_UV0 =
      CLIP(static_cast<int>(RDS_THDS_UV[0] + 0.5), 0, 1023);
  rTNR_HW.TNR_RESI_UV_SMOOTH_THD0.bits.TNR_RDS_THD_UV1 =
      CLIP(static_cast<int>(RDS_THDS_UV[1] + 0.5), 0, 1023);
  rTNR_HW.TNR_RESI_UV_SMOOTH_THD1.bits.TNR_RDS_THD_UV2 =
      CLIP(static_cast<int>(RDS_THDS_UV[2] + 0.5), 0, 1023);
  rTNR_HW.TNR_RESI_UV_SMOOTH_THD1.bits.TNR_RDS_THD_UV3 =
      CLIP(static_cast<int>(RDS_THDS_UV[3] + 0.5), 0, 1023);
  rTNR_HW.TNR_RESI_UV_SMOOTH_WGT0.bits.TNR_RDS_WGT_UV0 =
      CLIP(static_cast<int>(RDS_WGTS_UV[0] + 0.5), 0, 7);
  rTNR_HW.TNR_RESI_UV_SMOOTH_WGT0.bits.TNR_RDS_WGT_UV1 =
      CLIP(static_cast<int>(RDS_WGTS_UV[1] + 0.5), 0, 7);
  rTNR_HW.TNR_RESI_UV_SMOOTH_WGT0.bits.TNR_RDS_WGT_UV2 =
      CLIP(static_cast<int>(RDS_WGTS_UV[2] + 0.5), 0, 7);
  rTNR_HW.TNR_RESI_UV_SMOOTH_WGT0.bits.TNR_RDS_WGT_UV3 =
      CLIP(static_cast<int>(RDS_WGTS_UV[3] + 0.5), 0, 7);
  rTNR_HW.TNR_RESI_UV_SMOOTH_SLP0.bits.TNR_RDS_WGT_UV1_SLOPE =
      CLIP(static_cast<int>(RDS_SLOPS_UV[0] + 0.5), 0, 511);
  rTNR_HW.TNR_RESI_UV_SMOOTH_SLP0.bits.TNR_RDS_WGT_UV2_SLOPE =
      CLIP(static_cast<int>(RDS_SLOPS_UV[1] + 0.5), 0, 511);
  rTNR_HW.TNR_RESI_UV_SMOOTH_SLP0.bits.TNR_RDS_WGT_UV3_SLOPE =
      CLIP(static_cast<int>(RDS_SLOPS_UV[2] + 0.5), 0, 511);

  // Residue adjustment
  float RD_SLK_WEIGHT = static_cast<float>(rTNR_SW.TNR_RD_SLK_WEIGHT) / 64.0;
  float RD_SLK_RATE_INV =
      static_cast<float>(rTNR_SW.TNR_RD_SLK_RATE_INV) / 16.0;
  float RD_SLK_RATE = RD_SLK_WEIGHT / pow(RD_SLK_RATE_INV, scale_index);
  if (scale_index == 0)
    rTNR_HW.TNR_RD_ADAPTIVE_ADJUSTMENT_0.bits.TNR_RD_SLK_MAX =
        CLIP(static_cast<int>(
                 static_cast<float>(rTNR_SW.TNR_RD_THD0) * RD_SLK_RATE + 0.5),
             0, 255);
  else if (scale_index == 1)
    rTNR_HW.TNR_RD_ADAPTIVE_ADJUSTMENT_0.bits.TNR_RD_SLK_MAX =
        CLIP(static_cast<int>(
                 static_cast<float>(rTNR_SW.TNR_RD_THD1) * RD_SLK_RATE + 0.5),
             0, 255);
  else if (scale_index == 2)
    rTNR_HW.TNR_RD_ADAPTIVE_ADJUSTMENT_0.bits.TNR_RD_SLK_MAX =
        CLIP(static_cast<int>(
                 static_cast<float>(rTNR_SW.TNR_RD_THD2) * RD_SLK_RATE + 0.5),
             0, 255);
  else if (scale_index == 3)
    rTNR_HW.TNR_RD_ADAPTIVE_ADJUSTMENT_0.bits.TNR_RD_SLK_MAX =
        CLIP(static_cast<int>(
                 static_cast<float>(rTNR_SW.TNR_RD_THD3) * RD_SLK_RATE + 0.5),
             0, 255);
  else if (scale_index == 4)
    rTNR_HW.TNR_RD_ADAPTIVE_ADJUSTMENT_0.bits.TNR_RD_SLK_MAX =
        CLIP(static_cast<int>(
                 static_cast<float>(rTNR_SW.TNR_RD_THD4) * RD_SLK_RATE + 0.5),
             0, 255);
  else
    rTNR_HW.TNR_RD_ADAPTIVE_ADJUSTMENT_0.bits.TNR_RD_SLK_MAX =
        CLIP(static_cast<int>(
                 static_cast<float>(rTNR_SW.TNR_RD_THD5) * RD_SLK_RATE + 0.5),
             0, 255);

  // Maximum filtering
  int XD_THD0, XD_THD1;
  XD_THD0 = CLIP(rTNR_SW.TNR_XD_THD0, 0, 255);
  XD_THD1 = CLIP(rTNR_SW.TNR_XD_THD1, 0, 255);
  rTNR_HW.TNR_MEAN_DIFFERENCE2.bits.TNR_XD_MODE = rTNR_SW.TNR_XD_MODE;
  float XD_DOWN_RATE = static_cast<float>(rTNR_SW.TNR_XD_DOWN_RATE) / 16.0;
  rTNR_HW.TNR_MEAN_DIFFERENCE2.bits.TNR_XD_THD0 = static_cast<int>(
      static_cast<float>(XD_THD0) / pow(XD_DOWN_RATE, scale_index) + 0.5);
  rTNR_HW.TNR_MEAN_DIFFERENCE2.bits.TNR_XD_THD1 = static_cast<int>(
      static_cast<float>(XD_THD1) / pow(XD_DOWN_RATE, scale_index) + 0.5);
  // Slope
  int TNR_XD_THD_INV_TEMP = MAX(XD_THD1 - XD_THD0, 1);
  rTNR_HW.TNR_MEAN_DIFFERENCE2.bits.TNR_XD_THD_INV =
      CLIP((256 + (TNR_XD_THD_INV_TEMP >> 1)) / TNR_XD_THD_INV_TEMP, 0, 255);

  // MEMA and MVP
  rTNR_HW.TNR_MD_ADAPTIVE_ADJUSTMENT_2.bits.TNR_MD_PR_MLA_WT =
      rTNR_SW.TNR_MD_PR_MLA_WT;
  rTNR_HW.TNR_MD_ADAPTIVE_ADJUSTMENT_2.bits.TNR_MD_PR_MVP_WT =
      rTNR_SW.TNR_MD_PR_MVP_WT;

  rTNR_HW.TNR_MLA.bits.TNR_MLA_THD_DFT = rTNR_SW.TNR_MLA_THD_DFT;
  rTNR_HW.TNR_MVP_4.bits.TNR_MVP_THD_DFT = rTNR_SW.TNR_MVP_THD_DFT;

  rTNR_HW.TNR_MLA.bits.TNR_MLA_PR_EN = rTNR_SW.TNR_MLA_PR_EN;
  rTNR_HW.TNR_MVP_4.bits.TNR_MVP_PR_EN = rTNR_SW.TNR_MVP_PR_EN;
  rTNR_HW.TNR_MVP_1.bits.TNR_MVP_BM_MUL_MIN = static_cast<int>(0.25 * 64 + 0.5);
  rTNR_HW.TNR_MVP_1.bits.TNR_MVP_BM_MUL_MAX = static_cast<int>(1.00 * 64 + 0.5);
  rTNR_HW.TNR_MVP_1.bits.TNR_MVP_BM_TEM_MIN = static_cast<int>(0.25 * 64 + 0.5);
  rTNR_HW.TNR_MVP_1.bits.TNR_MVP_BM_TEM_MAX = static_cast<int>(0.25 * 64 + 0.5);
  rTNR_HW.TNR_MVP_2.bits.TNR_MVP_BM_ADD_MIN = static_cast<int>(0.50 * 64 + 0.5);
  rTNR_HW.TNR_MVP_2.bits.TNR_MVP_BM_ADD_MAX = static_cast<int>(0.50 * 64 + 0.5);
  rTNR_HW.TNR_MVP_2.bits.TNR_MVP_BM_ARRAY_00 = static_cast<int>(0.0 * 32 + 0.5);
  rTNR_HW.TNR_MVP_2.bits.TNR_MVP_BM_ARRAY_01 = static_cast<int>(1.0 * 32 + 0.5);
  rTNR_HW.TNR_MVP_3.bits.TNR_MVP_BM_ARRAY_11 = static_cast<int>(1.4 * 32 + 0.5);
  rTNR_HW.TNR_MVP_3.bits.TNR_MVP_BM_ARRAY_02 = static_cast<int>(2.0 * 32 + 0.5);
  rTNR_HW.TNR_MVP_3.bits.TNR_MVP_BM_ARRAY_12 = static_cast<int>(2.2 * 32 + 0.5);
  rTNR_HW.TNR_MVP_3.bits.TNR_MVP_BM_ARRAY_22 = static_cast<int>(2.8 * 32 + 0.5);

  rTNR_HW.TNR_MD_AME.bits.TNR_MD_MEMA_TEXT_EN = rTNR_SW.TNR_MD_MEMA_TEXT_EN;

  // High freq. difference
  rTNR_HW.TNR_HD_FEATURE.bits.TNR_HD_UV_RATE = rTNR_SW.TNR_HD_UV_RATE;
  rTNR_HW.TNR_HD_FEATURE.bits.TNR_HD_SAD_SHT = rTNR_SW.TNR_HD_SAD_SHT;

  // Difference fusion
  rTNR_HW.TNR_MD_FUSE.bits.TNR_MD_FUSE_RATE_M = rTNR_SW.TNR_MD_FUSE_RATE_M;
  rTNR_HW.TNR_MD_FUSE.bits.TNR_MD_FUSE_RATE_R = rTNR_SW.TNR_MD_FUSE_RATE_R;
  rTNR_HW.TNR_MD_FUSE.bits.TNR_MD_FUSE_RATE_A = rTNR_SW.TNR_MD_FUSE_RATE_A;
  rTNR_HW.TNR_MD_FUSE.bits.TNR_MD_FUSE_RATE_H = rTNR_SW.TNR_MD_FUSE_RATE_H;
  // ----------------------------------------------------------------

  // ------------------------ Mapping stage -------------------------
  // Motion accumulation
  rTNR_HW.TNR_CONFIDENCE_ACCUMULATION.bits.TNR_CM_ACCU_THD =
      CLIP(rTNR_SW.TNR_CM_ACCU_THD, 0, 255);
  rTNR_HW.TNR_ACCUMULATION.bits.TNR_ACCU_CM_WEIGHT = rTNR_SW.TNR_ACCU_CM_WEIGHT;
  rTNR_HW.TNR_ACCUMULATION.bits.TNR_ACCU_ME_WEIGHT = rTNR_SW.TNR_ACCU_ME_WEIGHT;

  // Blending curve
  rTNR_HW.TNR_TEMPORAL.bits.TNR_CM_EN = rTNR_SW.TNR_CM_EN;
  int BD_THD0_L_Y = 0;
  int BD_THD0_H_Y = 0;
  int BD_THD1_L_Y = 0;
  int BD_THD1_H_Y = 0;
  int BD_THD0_L_UV = 0;
  int BD_THD0_H_UV = 0;
  int BD_THD1_L_UV = 0;
  int BD_THD1_H_UV = 0;
  if (scale_index == 0) {
    BD_THD0_L_Y = rTNR_SW.TNR_BD_THD0_L_Y_S0;
    BD_THD0_H_Y = rTNR_SW.TNR_BD_THD0_H_Y_S0;
    BD_THD1_L_Y = rTNR_SW.TNR_BD_THD1_L_Y_S0;
    BD_THD1_H_Y = rTNR_SW.TNR_BD_THD1_H_Y_S0;
    BD_THD0_L_UV = rTNR_SW.TNR_BD_THD0_L_UV_S0;
    BD_THD0_H_UV = rTNR_SW.TNR_BD_THD0_H_UV_S0;
    BD_THD1_L_UV = rTNR_SW.TNR_BD_THD1_L_UV_S0;
    BD_THD1_H_UV = rTNR_SW.TNR_BD_THD1_H_UV_S0;
  } else if (scale_index == 1) {
    BD_THD0_L_Y = rTNR_SW.TNR_BD_THD0_L_Y_S1;
    BD_THD0_H_Y = rTNR_SW.TNR_BD_THD0_H_Y_S1;
    BD_THD1_L_Y = rTNR_SW.TNR_BD_THD1_L_Y_S1;
    BD_THD1_H_Y = rTNR_SW.TNR_BD_THD1_H_Y_S1;
    BD_THD0_L_UV = rTNR_SW.TNR_BD_THD0_L_UV_S1;
    BD_THD0_H_UV = rTNR_SW.TNR_BD_THD0_H_UV_S1;
    BD_THD1_L_UV = rTNR_SW.TNR_BD_THD1_L_UV_S1;
    BD_THD1_H_UV = rTNR_SW.TNR_BD_THD1_H_UV_S1;
  } else if (scale_index == 2) {
    BD_THD0_L_Y = rTNR_SW.TNR_BD_THD0_L_Y_S2;
    BD_THD0_H_Y = rTNR_SW.TNR_BD_THD0_H_Y_S2;
    BD_THD1_L_Y = rTNR_SW.TNR_BD_THD1_L_Y_S2;
    BD_THD1_H_Y = rTNR_SW.TNR_BD_THD1_H_Y_S2;
    BD_THD0_L_UV = rTNR_SW.TNR_BD_THD0_L_UV_S2;
    BD_THD0_H_UV = rTNR_SW.TNR_BD_THD0_H_UV_S2;
    BD_THD1_L_UV = rTNR_SW.TNR_BD_THD1_L_UV_S2;
    BD_THD1_H_UV = rTNR_SW.TNR_BD_THD1_H_UV_S2;
  } else if (scale_index == 3) {
    BD_THD0_L_Y = rTNR_SW.TNR_BD_THD0_L_Y_S3;
    BD_THD0_H_Y = rTNR_SW.TNR_BD_THD0_H_Y_S3;
    BD_THD1_L_Y = rTNR_SW.TNR_BD_THD1_L_Y_S3;
    BD_THD1_H_Y = rTNR_SW.TNR_BD_THD1_H_Y_S3;
    BD_THD0_L_UV = rTNR_SW.TNR_BD_THD0_L_UV_S3;
    BD_THD0_H_UV = rTNR_SW.TNR_BD_THD0_H_UV_S3;
    BD_THD1_L_UV = rTNR_SW.TNR_BD_THD1_L_UV_S3;
    BD_THD1_H_UV = rTNR_SW.TNR_BD_THD1_H_UV_S3;
  } else if (scale_index == 4) {
    BD_THD0_L_Y = rTNR_SW.TNR_BD_THD0_L_Y_S4;
    BD_THD0_H_Y = rTNR_SW.TNR_BD_THD0_H_Y_S4;
    BD_THD1_L_Y = rTNR_SW.TNR_BD_THD1_L_Y_S4;
    BD_THD1_H_Y = rTNR_SW.TNR_BD_THD1_H_Y_S4;
    BD_THD0_L_UV = rTNR_SW.TNR_BD_THD0_L_UV_S4;
    BD_THD0_H_UV = rTNR_SW.TNR_BD_THD0_H_UV_S4;
    BD_THD1_L_UV = rTNR_SW.TNR_BD_THD1_L_UV_S4;
    BD_THD1_H_UV = rTNR_SW.TNR_BD_THD1_H_UV_S4;
  } else {
    BD_THD0_L_Y = rTNR_SW.TNR_BD_THD0_L_Y_S5;
    BD_THD0_H_Y = rTNR_SW.TNR_BD_THD0_H_Y_S5;
    BD_THD1_L_Y = rTNR_SW.TNR_BD_THD1_L_Y_S5;
    BD_THD1_H_Y = rTNR_SW.TNR_BD_THD1_H_Y_S5;
    BD_THD0_L_UV = rTNR_SW.TNR_BD_THD0_L_UV_S5;
    BD_THD0_H_UV = rTNR_SW.TNR_BD_THD0_H_UV_S5;
    BD_THD1_L_UV = rTNR_SW.TNR_BD_THD1_L_UV_S5;
    BD_THD1_H_UV = rTNR_SW.TNR_BD_THD1_H_UV_S5;
  }
  rTNR_HW.TNR_BD_THD0_Y_CURVE0.bits.TNR_BD_THD0_0_Y =
      static_cast<int> CLIP(BD_THD0_L_Y, 0, 127);
  rTNR_HW.TNR_BD_THD0_Y_CURVE0.bits.TNR_BD_THD0_1_Y = static_cast<int> CLIP(
      ((BD_THD0_H_Y - BD_THD0_L_Y) + 2) / 4.0 + BD_THD0_L_Y, 0, 127);
  rTNR_HW.TNR_BD_THD0_Y_CURVE1.bits.TNR_BD_THD0_2_Y = static_cast<int> CLIP(
      ((BD_THD0_H_Y - BD_THD0_L_Y) * 2 + 2) / 4.0 + BD_THD0_L_Y, 0, 127);
  rTNR_HW.TNR_BD_THD0_Y_CURVE1.bits.TNR_BD_THD0_3_Y = static_cast<int> CLIP(
      ((BD_THD0_H_Y - BD_THD0_L_Y) * 3 + 2) / 4.0 + BD_THD0_L_Y, 0, 127);
  rTNR_HW.TNR_BD_THD0_Y_CURVE2.bits.TNR_BD_THD0_4_Y =
      static_cast<int> CLIP(BD_THD0_H_Y, 0, 127);
  rTNR_HW.TNR_BD_THD1_Y_CURVE0.bits.TNR_BD_THD1_0_Y =
      static_cast<int> CLIP(BD_THD1_L_Y, 0, 127);
  rTNR_HW.TNR_BD_THD1_Y_CURVE0.bits.TNR_BD_THD1_1_Y = static_cast<int> CLIP(
      ((BD_THD1_H_Y - BD_THD1_L_Y) + 2) / 4.0 + BD_THD1_L_Y, 0, 127);
  rTNR_HW.TNR_BD_THD1_Y_CURVE1.bits.TNR_BD_THD1_2_Y = static_cast<int> CLIP(
      ((BD_THD1_H_Y - BD_THD1_L_Y) * 2 + 2) / 4.0 + BD_THD1_L_Y, 0, 127);
  rTNR_HW.TNR_BD_THD1_Y_CURVE1.bits.TNR_BD_THD1_3_Y = static_cast<int> CLIP(
      ((BD_THD1_H_Y - BD_THD1_L_Y) * 3 + 2) / 4.0 + BD_THD1_L_Y, 0, 127);
  rTNR_HW.TNR_BD_THD1_Y_CURVE2.bits.TNR_BD_THD1_4_Y =
      static_cast<int> CLIP(BD_THD1_H_Y, 0, 127);
  rTNR_HW.TNR_BD_THD0_UV_CURVE0.bits.TNR_BD_THD0_0_UV =
      static_cast<int> CLIP(BD_THD0_L_UV, 0, 127);
  rTNR_HW.TNR_BD_THD0_UV_CURVE0.bits.TNR_BD_THD0_1_UV = static_cast<int> CLIP(
      ((BD_THD0_H_UV - BD_THD0_L_UV) + 2) / 4.0 + BD_THD0_L_UV, 0, 127);
  rTNR_HW.TNR_BD_THD0_UV_CURVE1.bits.TNR_BD_THD0_2_UV = static_cast<int> CLIP(
      ((BD_THD0_H_UV - BD_THD0_L_UV) * 2 + 2) / 4.0 + BD_THD0_L_UV, 0, 127);
  rTNR_HW.TNR_BD_THD0_UV_CURVE1.bits.TNR_BD_THD0_3_UV = static_cast<int> CLIP(
      ((BD_THD0_H_UV - BD_THD0_L_UV) * 3 + 2) / 4.0 + BD_THD0_L_UV, 0, 127);
  rTNR_HW.TNR_BD_THD0_UV_CURVE2.bits.TNR_BD_THD0_4_UV =
      static_cast<int> CLIP(BD_THD0_H_UV, 0, 127);
  rTNR_HW.TNR_BD_THD1_UV_CURVE0.bits.TNR_BD_THD1_0_UV =
      static_cast<int> CLIP(BD_THD1_L_UV, 0, 127);
  rTNR_HW.TNR_BD_THD1_UV_CURVE0.bits.TNR_BD_THD1_1_UV = static_cast<int> CLIP(
      ((BD_THD1_H_UV - BD_THD1_L_UV) + 2) / 4.0 + BD_THD1_L_UV, 0, 127);
  rTNR_HW.TNR_BD_THD1_UV_CURVE1.bits.TNR_BD_THD1_2_UV = static_cast<int> CLIP(
      ((BD_THD1_H_UV - BD_THD1_L_UV) * 2 + 2) / 4.0 + BD_THD1_L_UV, 0, 127);
  rTNR_HW.TNR_BD_THD1_UV_CURVE1.bits.TNR_BD_THD1_3_UV = static_cast<int> CLIP(
      ((BD_THD1_H_UV - BD_THD1_L_UV) * 3 + 2) / 4.0 + BD_THD1_L_UV, 0, 127);
  rTNR_HW.TNR_BD_THD1_UV_CURVE2.bits.TNR_BD_THD1_4_UV =
      static_cast<int> CLIP(BD_THD1_H_UV, 0, 127);

  // Mapping prior
  rTNR_HW.TNR_PR_THD_CURVE0.bits.TNR_PR_THD_MAX0 = rTNR_SW.TNR_PR_THD_MAX0;
  rTNR_HW.TNR_PR_THD_CURVE0.bits.TNR_PR_THD_MAX1 = rTNR_SW.TNR_PR_THD_MAX1;
  rTNR_HW.TNR_PR_THD_CURVE0.bits.TNR_PR_THD_MAX2 = rTNR_SW.TNR_PR_THD_MAX2;
  rTNR_HW.TNR_PR_THD_CURVE0.bits.TNR_PR_THD_MAX3 = rTNR_SW.TNR_PR_THD_MAX3;
  rTNR_HW.TNR_PR_THD_CURVE1.bits.TNR_PR_THD_MAX4 = rTNR_SW.TNR_PR_THD_MAX4;
  rTNR_HW.TNR_PR_THD_CURVE1.bits.TNR_PR_THD_MAX5 = rTNR_SW.TNR_PR_THD_MAX5;
  rTNR_HW.TNR_PR_THD_CURVE1.bits.TNR_PR_THD_MAX6 = rTNR_SW.TNR_PR_THD_MAX6;
  rTNR_HW.TNR_PR_THD_CURVE1.bits.TNR_PR_THD_MAX7 = rTNR_SW.TNR_PR_THD_MAX7;
  rTNR_HW.TNR_PR_THD_CURVE2.bits.TNR_PR_THD_MAX8 = rTNR_SW.TNR_PR_THD_MAX8;

  // Enhancement rate
  rTNR_HW.TNR_ENHANCEMENT_RATE.bits.TNR_ER_EN = rTNR_SW.TNR_ER_EN;
  rTNR_HW.TNR_ENHANCEMENT_RATE.bits.TNR_ER_RATE = rTNR_SW.TNR_ER_RATE;
  rTNR_HW.TNR_ENHANCEMENT_RATE.bits.TNR_ER_MAX = rTNR_SW.TNR_ER_MAX;
  rTNR_HW.TNR_ER_ALPHA.bits.TNR_ER_MODE = rTNR_SW.TNR_ER_MODE;
  rTNR_HW.TNR_ER_ALPHA.bits.TNR_ER_WT_E = rTNR_SW.TNR_ER_WT_E;

  // Luminance control
  rTNR_HW.TNR_TEMPORAL.bits.TNR_LC_EN = rTNR_SW.TNR_LC_EN;
  rTNR_HW.TNR_LC_THD_CURVE0.bits.TNR_LC_THD_MAX0 =
      CLIP(rTNR_SW.TNR_LC_THD_MAX0, 0, 31);
  rTNR_HW.TNR_LC_THD_CURVE0.bits.TNR_LC_THD_MAX1 =
      CLIP(rTNR_SW.TNR_LC_THD_MAX1, 0, 31);
  rTNR_HW.TNR_LC_THD_CURVE0.bits.TNR_LC_THD_MAX2 =
      CLIP(rTNR_SW.TNR_LC_THD_MAX2, 0, 31);
  rTNR_HW.TNR_LC_THD_CURVE0.bits.TNR_LC_THD_MAX3 =
      CLIP(rTNR_SW.TNR_LC_THD_MAX3, 0, 31);
  rTNR_HW.TNR_LC_THD_CURVE1.bits.TNR_LC_THD_MAX4 =
      CLIP(rTNR_SW.TNR_LC_THD_MAX4, 0, 31);
  rTNR_HW.TNR_LC_THD_CURVE1.bits.TNR_LC_THD_MAX5 =
      CLIP(rTNR_SW.TNR_LC_THD_MAX5, 0, 31);
  rTNR_HW.TNR_LC_THD_CURVE1.bits.TNR_LC_THD_MAX6 =
      CLIP(rTNR_SW.TNR_LC_THD_MAX6, 0, 31);
  rTNR_HW.TNR_LC_THD_CURVE1.bits.TNR_LC_THD_MAX7 =
      CLIP(rTNR_SW.TNR_LC_THD_MAX7, 0, 31);
  rTNR_HW.TNR_LC_THD_CURVE2.bits.TNR_LC_THD_MAX8 =
      CLIP(rTNR_SW.TNR_LC_THD_MAX8, 0, 31);
  rTNR_HW.TNR_LC_DET_0.bits.TNR_LC_FD_CTR0 = 0;    // rTNR_SW.TNR_LC_FD_CTR0;
  rTNR_HW.TNR_LC_DET_0.bits.TNR_LC_FD_CTR1 = 0;    // rTNR_SW.TNR_LC_FD_CTR1;
  rTNR_HW.TNR_LC_DET_0.bits.TNR_LC_FD_CTR2 = 255;  // rTNR_SW.TNR_LC_FD_CTR2;
  rTNR_HW.TNR_LC_DET_1.bits.TNR_LC_GD_CTR0 = 0;    // rTNR_SW.TNR_LC_GD_CTR0;
  rTNR_HW.TNR_LC_DET_1.bits.TNR_LC_GD_CTR1 = 0;    // rTNR_SW.TNR_LC_GD_CTR1;
  rTNR_HW.TNR_LC_DET_1.bits.TNR_LC_GD_CTR2 = 255;  // rTNR_SW.TNR_LC_GD_CTR2;
  rTNR_HW.TNR_LC_DET_2.bits.TNR_LC_MD_CTR0 = 16;   // rTNR_SW.TNR_LC_MD_CTR0;
  rTNR_HW.TNR_LC_DET_2.bits.TNR_LC_MD_CTR1 = 0;    // rTNR_SW.TNR_LC_MD_CTR1;
  rTNR_HW.TNR_LC_DET_2.bits.TNR_LC_MD_CTR2 = 128;  // rTNR_SW.TNR_LC_MD_CTR2;
  rTNR_HW.TNR_LC_DET_3.bits.TNR_LC_RD_CTR0 = 0;    // rTNR_SW.TNR_LC_RD_CTR0;
  rTNR_HW.TNR_LC_DET_3.bits.TNR_LC_RD_CTR1 = 0;    // rTNR_SW.TNR_LC_RD_CTR1;
  rTNR_HW.TNR_LC_DET_3.bits.TNR_LC_RD_CTR2 = 255;  // rTNR_SW.TNR_LC_RD_CTR2;
  rTNR_HW.TNR_LC_DET_4.bits.TNR_LC_DET_EN = 0;

  // Shading link
  rTNR_HW.TNR_TEMPORAL.bits.TNR_SLK_EN = rTNR_SW.TNR_SLK_EN;
  rTNR_HW.TNR_SHADING_LINK0.bits.TNR_SL_THD_MAX0 =
      CLIP(rTNR_SW.TNR_SL_THD_MAX0, 0, 31);
  rTNR_HW.TNR_SHADING_LINK0.bits.TNR_SL_THD_MAX1 =
      CLIP(rTNR_SW.TNR_SL_THD_MAX1, 0, 31);
  rTNR_HW.TNR_SHADING_LINK0.bits.TNR_SL_THD_MAX2 =
      CLIP(rTNR_SW.TNR_SL_THD_MAX2, 0, 31);
  rTNR_HW.TNR_SHADING_LINK1.bits.TNR_SL_THD_MAX3 =
      CLIP(rTNR_SW.TNR_SL_THD_MAX3, 0, 31);
  rTNR_HW.TNR_SHADING_LINK1.bits.TNR_SL_THD_MAX4 =
      CLIP(rTNR_SW.TNR_SL_THD_MAX4, 0, 31);

  // Aggressive blending
  rTNR_HW.TNR_TEMPORAL.bits.TNR_AB_EN = rTNR_SW.TNR_AB_EN;
  rTNR_HW.TNR_AGGRESSIVE_BLENDING0.bits.TNR_AB_THD_MAX =
      CLIP(rTNR_SW.TNR_AB_THD_MAX, 0, 127);
  rTNR_HW.TNR_AGGRESSIVE_BLENDING0.bits.TNR_AB_GF_MIN =
      CLIP(rTNR_SW.TNR_AB_GF_MIN, 0, 256);
  //   rTNR_HW.TNR_AGGRESSIVE_BLENDING1.bits.TNR_AB_NES_EN =
  //       0;  // rTNR_SW.TNR_NES_EN;
  //   rTNR_HW.TNR_AGGRESSIVE_BLENDING1.bits.TNR_AB_NES_RATE = 16;
  //   rTNR_HW.TNR_AGGRESSIVE_BLENDING1.bits.TNR_AB_NES_MAX = 8;
  rTNR_HW.TNR_AB_ALPHA.bits.TNR_AB_MODE = 0;
  rTNR_HW.TNR_AB_ALPHA.bits.TNR_AB_WT_E = 16;
  rTNR_HW.TNR_AB_ALPHA.bits.TNR_AB_WT_T = 8;

  // Alpha mapping
  float ALPHA_DOWN_RATE_Y =
      static_cast<float>(rTNR_SW.TNR_ALPHA_DOWN_RATE_Y) / 255.0;
  rTNR_HW.TNR_TNR_STR_Y.bits.TNR_ALPHA_MAX_Y =
      CLIP(static_cast<int>(static_cast<float>(rTNR_SW.TNR_ALPHA_MAX_Y) *
                                pow(ALPHA_DOWN_RATE_Y, 5 - scale_index) +
                            0.5),
           0, 1024);
  rTNR_HW.TNR_TNR_STR_Y.bits.TNR_ALPHA_MIN_Y =
      CLIP(rTNR_SW.TNR_ALPHA_MIN_Y, 0, 1024);
  // rTNR_HW.TNR_TNR_STR_Y.bits.TNR_ALPHA_MIN_Y = 0;
  if (scale_index == 0) {
    rTNR_HW.TNR_TNR_STR_Y.bits.TNR_ALPHA_RATE_Y =
        CLIP(rTNR_SW.TNR_ALPHA_RATE_Y0, 0, 32);
  } else if (scale_index == 1) {
    rTNR_HW.TNR_TNR_STR_Y.bits.TNR_ALPHA_RATE_Y =
        CLIP(rTNR_SW.TNR_ALPHA_RATE_Y1, 0, 32);
  } else if (scale_index == 2) {
    rTNR_HW.TNR_TNR_STR_Y.bits.TNR_ALPHA_RATE_Y =
        CLIP(rTNR_SW.TNR_ALPHA_RATE_Y2, 0, 32);
  } else if (scale_index == 3) {
    rTNR_HW.TNR_TNR_STR_Y.bits.TNR_ALPHA_RATE_Y =
        CLIP(rTNR_SW.TNR_ALPHA_RATE_Y3, 0, 32);
  } else if (scale_index == 4) {
    rTNR_HW.TNR_TNR_STR_Y.bits.TNR_ALPHA_RATE_Y =
        CLIP(rTNR_SW.TNR_ALPHA_RATE_Y4, 0, 32);
  } else {
    rTNR_HW.TNR_TNR_STR_Y.bits.TNR_ALPHA_RATE_Y =
        CLIP(rTNR_SW.TNR_ALPHA_RATE_Y5, 0, 32);
  }
  // rTNR_HW.TNR_TNR_STR_Y.bits.TNR_ALPHA_ONE_EN =
  // CLIP(rTNR_SW.TNR_ALPHA_ONE_EN, 0, 1);
  rTNR_HW.TNR_TNR_STR_Y.bits.TNR_ALPHA_ONE_EN = 0;

  double ALPHA_DOWN_RATE_UV =
      static_cast<double>(rTNR_SW.TNR_ALPHA_DOWN_RATE_UV) / 255.0;
  rTNR_HW.TNR_TNR_STR_UV.bits.TNR_ALPHA_MAX_UV =
      CLIP(static_cast<int>(static_cast<double>(rTNR_SW.TNR_ALPHA_MAX_UV) *
                                pow(ALPHA_DOWN_RATE_UV, 5 - scale_index) +
                            0.5),
           0, 1024);

  rTNR_HW.TNR_TNR_STR_UV.bits.TNR_ALPHA_MIN_UV =
      CLIP(rTNR_SW.TNR_ALPHA_MIN_UV, 0, 1024);
  // rTNR_HW.tnr_tnr_str_uv.bits.TNR_ALPHA_MIN_UV = 0;
  if (scale_index == 0) {
    rTNR_HW.TNR_TNR_STR_UV.bits.TNR_ALPHA_RATE_UV =
        CLIP(rTNR_SW.TNR_ALPHA_RATE_UV0, 0, 32);
  } else if (scale_index == 1) {
    rTNR_HW.TNR_TNR_STR_UV.bits.TNR_ALPHA_RATE_UV =
        CLIP(rTNR_SW.TNR_ALPHA_RATE_UV1, 0, 32);
  } else if (scale_index == 2) {
    rTNR_HW.TNR_TNR_STR_UV.bits.TNR_ALPHA_RATE_UV =
        CLIP(rTNR_SW.TNR_ALPHA_RATE_UV2, 0, 32);
  } else if (scale_index == 3) {
    rTNR_HW.TNR_TNR_STR_UV.bits.TNR_ALPHA_RATE_UV =
        CLIP(rTNR_SW.TNR_ALPHA_RATE_UV3, 0, 32);
  } else if (scale_index == 4) {
    rTNR_HW.TNR_TNR_STR_UV.bits.TNR_ALPHA_RATE_UV =
        CLIP(rTNR_SW.TNR_ALPHA_RATE_UV4, 0, 32);
  } else {
    rTNR_HW.TNR_TNR_STR_UV.bits.TNR_ALPHA_RATE_UV =
        CLIP(rTNR_SW.TNR_ALPHA_RATE_UV5, 0, 32);
  }
  rTNR_HW.TNR_ACCT_CONSTANT.bits.TNR_ACCU_CONSTANT = rTNR_SW.TNR_ACCU_CONSTANT;
  // Strength control
  rTNR_HW.TNR_ALPHA_CM.bits.TNR_ALPHA_CM_EN = rTNR_SW.TNR_ALPHA_CM_EN;
  rTNR_HW.TNR_ALPHA_CM.bits.TNR_ALPHA_CM_MODE = rTNR_SW.TNR_ALPHA_CM_MODE;
  // Valid-bit
  rTNR_HW.TNR_TEMPORAL.bits.TNR_VB_EN = rTNR_SW.TNR_VB_EN;
  rTNR_HW.TNR_VALID_BIT_ADJUSTMENT.bits.TNR_VB_RATE_INC = 256;

  // NR3D35 calculation and blending
  rTNR_HW.TNR_MVP_0.bits.TNR_MVP_EN = 0;
  rTNR_HW.TNR_MLA.bits.TNR_MLA_EN = 0;

  // Dynamic maximum alpha
  rTNR_HW.TNR_DYNAMIC_MAX_ALPHA_0.bits.TNR_DMA_EN = 0;
  float STD_DOWN_RATE =
      static_cast<float>(rTNR_SW.TNR_DMA_STD_DOWN_RATE) / 16.0;
  float STD_TARGET = static_cast<float>(rTNR_SW.TNR_DMA_STD_TARGET) / 64.0;
  int STD_PRECISION = rTNR_SW.TNR_DMA_STD_PRECISION;
  float STD_scale0 = static_cast<float>(rTNR_SW.TNR_DMA_STD_EST) /
                     static_cast<float>(STD_PRECISION);
  float STD = MAX(STD_scale0 / pow(STD_DOWN_RATE, scale_index), STD_TARGET);
  float max_alpha_for_std_target = 1024 *
                                   (STD * STD - STD_TARGET * STD_TARGET) /
                                   (STD * STD + STD_TARGET * STD_TARGET);
  if (rTNR_SW.TNR_DMA_FORCE_ALPHA_EN == 1)
    max_alpha_for_std_target =
        static_cast<float>(rTNR_SW.TNR_DMA_FORCE_ALPHA_CLIP);
  int DMA_LB0_Y = rTNR_SW.TNR_DMA_LB0_Y;
  int DMA_LB1_Y = rTNR_SW.TNR_DMA_LB1_Y;
  int DMA_LB2_Y = rTNR_SW.TNR_DMA_LB2_Y;
  int DMA_LB3_Y = rTNR_SW.TNR_DMA_LB3_Y;
  int DMA_LB4_Y = rTNR_SW.TNR_DMA_LB4_Y;
  int DMA_LB5_Y = rTNR_SW.TNR_DMA_LB5_Y;
  int DMA_LB6_Y = rTNR_SW.TNR_DMA_LB6_Y;
  int DMA_LB7_Y = rTNR_SW.TNR_DMA_LB7_Y;
  int DMA_LB8_Y = rTNR_SW.TNR_DMA_LB8_Y;
  int DMA_LB0_UV = rTNR_SW.TNR_DMA_LB0_UV;
  int DMA_LB1_UV = rTNR_SW.TNR_DMA_LB1_UV;
  int DMA_LB2_UV = rTNR_SW.TNR_DMA_LB2_UV;
  int DMA_LB3_UV = rTNR_SW.TNR_DMA_LB3_UV;
  int DMA_LB4_UV = rTNR_SW.TNR_DMA_LB4_UV;
  int DMA_LB5_UV = rTNR_SW.TNR_DMA_LB5_UV;
  int DMA_LB6_UV = rTNR_SW.TNR_DMA_LB6_UV;
  int DMA_LB7_UV = rTNR_SW.TNR_DMA_LB7_UV;
  int DMA_LB8_UV = rTNR_SW.TNR_DMA_LB8_UV;

  rTNR_HW.TNR_DMA_LB_Y_CURVE0.bits.TNR_DMA_LB0_Y =
      CLIP(DMA_LB0_Y, 0, static_cast<int>(max_alpha_for_std_target));
  rTNR_HW.TNR_DMA_LB_Y_CURVE0.bits.TNR_DMA_LB1_Y =
      CLIP(DMA_LB1_Y, 0, static_cast<int>(max_alpha_for_std_target));
  rTNR_HW.TNR_DMA_LB_Y_CURVE1.bits.TNR_DMA_LB2_Y =
      CLIP(DMA_LB2_Y, 0, static_cast<int>(max_alpha_for_std_target));
  rTNR_HW.TNR_DMA_LB_Y_CURVE1.bits.TNR_DMA_LB3_Y =
      CLIP(DMA_LB3_Y, 0, static_cast<int>(max_alpha_for_std_target));
  rTNR_HW.TNR_DMA_LB_Y_CURVE2.bits.TNR_DMA_LB4_Y =
      CLIP(DMA_LB4_Y, 0, static_cast<int>(max_alpha_for_std_target));
  rTNR_HW.TNR_DMA_LB_Y_CURVE2.bits.TNR_DMA_LB5_Y =
      CLIP(DMA_LB5_Y, 0, static_cast<int>(max_alpha_for_std_target));
  rTNR_HW.TNR_DMA_LB_Y_CURVE3.bits.TNR_DMA_LB6_Y =
      CLIP(DMA_LB6_Y, 0, static_cast<int>(max_alpha_for_std_target));
  rTNR_HW.TNR_DMA_LB_Y_CURVE3.bits.TNR_DMA_LB7_Y =
      CLIP(DMA_LB7_Y, 0, static_cast<int>(max_alpha_for_std_target));
  rTNR_HW.TNR_DMA_LB_Y_CURVE4.bits.TNR_DMA_LB8_Y =
      CLIP(DMA_LB8_Y, 0, static_cast<int>(max_alpha_for_std_target));
  rTNR_HW.TNR_DMA_LB_UV_CURVE0.bits.TNR_DMA_LB0_UV =
      CLIP(DMA_LB0_UV, 0, static_cast<int>(max_alpha_for_std_target));
  rTNR_HW.TNR_DMA_LB_UV_CURVE0.bits.TNR_DMA_LB1_UV =
      CLIP(DMA_LB1_UV, 0, static_cast<int>(max_alpha_for_std_target));
  rTNR_HW.TNR_DMA_LB_UV_CURVE1.bits.TNR_DMA_LB2_UV =
      CLIP(DMA_LB2_UV, 0, static_cast<int>(max_alpha_for_std_target));
  rTNR_HW.TNR_DMA_LB_UV_CURVE1.bits.TNR_DMA_LB3_UV =
      CLIP(DMA_LB3_UV, 0, static_cast<int>(max_alpha_for_std_target));
  rTNR_HW.TNR_DMA_LB_UV_CURVE2.bits.TNR_DMA_LB4_UV =
      CLIP(DMA_LB4_UV, 0, static_cast<int>(max_alpha_for_std_target));
  rTNR_HW.TNR_DMA_LB_UV_CURVE2.bits.TNR_DMA_LB5_UV =
      CLIP(DMA_LB5_UV, 0, static_cast<int>(max_alpha_for_std_target));
  rTNR_HW.TNR_DMA_LB_UV_CURVE3.bits.TNR_DMA_LB6_UV =
      CLIP(DMA_LB6_UV, 0, static_cast<int>(max_alpha_for_std_target));
  rTNR_HW.TNR_DMA_LB_UV_CURVE3.bits.TNR_DMA_LB7_UV =
      CLIP(DMA_LB7_UV, 0, static_cast<int>(max_alpha_for_std_target));
  rTNR_HW.TNR_DMA_LB_UV_CURVE4.bits.TNR_DMA_LB8_UV =
      CLIP(DMA_LB8_UV, 0, static_cast<int>(max_alpha_for_std_target));

  rTNR_HW.TNR_DYNAMIC_MAX_ALPHA_0.bits.TNR_DMA_EDGE_INV =
      rTNR_SW.TNR_DMA_EDGE_INV;
  rTNR_HW.TNR_DYNAMIC_MAX_ALPHA_5.bits.TNR_DMA_EDGE_RATE =
      rTNR_SW.TNR_DMA_EDGE_RATE;
  rTNR_HW.TNR_DYNAMIC_MAX_ALPHA_5.bits.TNR_DMA_CONF_EDGE_RATE =
      rTNR_SW.TNR_DMA_CONF_EDGE_RATE;
  rTNR_HW.TNR_DYNAMIC_MAX_ALPHA_5.bits.TNR_DMA_CONF_TEXT_RATE =
      rTNR_SW.TNR_DMA_CONF_TEXT_RATE;
  rTNR_HW.TNR_DYNAMIC_MAX_ALPHA_5.bits.TNR_DMA_EDGE_EN =
      rTNR_SW.TNR_DMA_EDGE_EN;

  int DMA_MAX;
  if (scale_index == 0)
    DMA_MAX = rTNR_SW.TNR_DMA_ALPHA_MAX0;
  else if (scale_index == 1)
    DMA_MAX = rTNR_SW.TNR_DMA_ALPHA_MAX1;
  else if (scale_index == 2)
    DMA_MAX = rTNR_SW.TNR_DMA_ALPHA_MAX2;
  else if (scale_index == 3)
    DMA_MAX = rTNR_SW.TNR_DMA_ALPHA_MAX3;
  else if (scale_index == 4)
    DMA_MAX = rTNR_SW.TNR_DMA_ALPHA_MAX4;
  else
    DMA_MAX = rTNR_SW.TNR_DMA_ALPHA_MAX5;
  rTNR_HW.TNR_DYNAMIC_MAX_ALPHA_5.bits.TNR_DMA_MAX =
      CLIP(DMA_MAX, 0, static_cast<int>(max_alpha_for_std_target));

  rTNR_HW.TNR_DMA_OPT.bits.TNR_DMA_OPT_Y = rTNR_SW.TNR_DMA_OPT_Y;
  rTNR_HW.TNR_DMA_OPT.bits.TNR_DMA_OPT_UV =
      rTNR_HW.TNR_DMA_OPT.bits.TNR_DMA_OPT_Y;
  rTNR_HW.TNR_DMA_OPT.bits.TNR_DMA_OPT_MODE = rTNR_SW.TNR_DMA_OPT_MODE;
  rTNR_HW.TNR_WTC_OPT.bits.TNR_WTC_OPT_EN = rTNR_SW.TNR_WTC_OPT_EN;

  // ----------------------------------------------------------------

  // ----------------------- Blending stage -------------------------
  // Spatial-temporal NLM
  rTNR_HW.TNR_STNLM_0.bits.TNR_STNLM_EN = 0;
  rTNR_HW.TNR_STNLM_0.bits.TNR_STNLM_UV = rTNR_SW.TNR_STNLM_UV;
  float STNLM_STD_DOWN_RATE =
      static_cast<float>(rTNR_SW.TNR_STNLM_STD_DOWN_RATE) / 16.0;
  rTNR_HW.TNR_STNLM_1.bits.TNR_STNLM_STD_MIN =
      static_cast<int>(static_cast<float>(rTNR_SW.TNR_STNLM_STD_MIN) /
                           pow(STNLM_STD_DOWN_RATE, scale_index) +
                       0.5);
  rTNR_HW.TNR_STNLM_1.bits.TNR_STNLM_STD_MAX =
      static_cast<int>(static_cast<float>(rTNR_SW.TNR_STNLM_STD_MAX) /
                           pow(STNLM_STD_DOWN_RATE, scale_index) +
                       0.5);
  rTNR_HW.TNR_DIV_INV1.bits.TNR_STNLM_STD_MAX_SLOPE =
      (1024 * (rTNR_HW.TNR_STNLM_1.bits.TNR_STNLM_STD_MAX -
               rTNR_HW.TNR_STNLM_1.bits.TNR_STNLM_STD_MIN) +
       (rTNR_HW.TNR_MULTISCALE_ROLLING.bits.TNR_MS_ALPHA_PRECISION >> 1)) /
      rTNR_HW.TNR_MULTISCALE_ROLLING.bits.TNR_MS_ALPHA_PRECISION;
  rTNR_HW.TNR_STNLM_2.bits.TNR_STNLM_ALPHA_EN = rTNR_SW.TNR_STNLM_ALPHA_EN;
  rTNR_HW.TNR_STNLM_2.bits.TNR_STNLM_LUMA_THD0 = rTNR_SW.TNR_STNLM_LUMA_THD0;
  rTNR_HW.TNR_STNLM_2.bits.TNR_STNLM_LUMA_THD1 = rTNR_SW.TNR_STNLM_LUMA_THD1;
  rTNR_HW.TNR_STNLM_2.bits.TNR_STNLM_LUMA_RATE0 = rTNR_SW.TNR_STNLM_LUMA_RATE0;
  rTNR_HW.TNR_STNLM_3.bits.TNR_STNLM_LUMA_RATE1 = rTNR_SW.TNR_STNLM_LUMA_RATE1;
  // Slope
  int TNR_STNLM_LUMA_RATE1_SLOPE_TEMP =
      MAX(rTNR_HW.TNR_STNLM_2.bits.TNR_STNLM_LUMA_THD1 -
              rTNR_HW.TNR_STNLM_2.bits.TNR_STNLM_LUMA_THD0,
          1);
  rTNR_HW.TNR_DIV_INV2.bits.TNR_STNLM_LUMA_RATE1_SLOPE =
      (1024 * (rTNR_HW.TNR_STNLM_3.bits.TNR_STNLM_LUMA_RATE1 -
               rTNR_HW.TNR_STNLM_2.bits.TNR_STNLM_LUMA_RATE0) +
       (TNR_STNLM_LUMA_RATE1_SLOPE_TEMP >> 1)) /
      TNR_STNLM_LUMA_RATE1_SLOPE_TEMP;
  rTNR_HW.TNR_STNLM_3.bits.TNR_STNLM_EDGE_THD0 = rTNR_SW.TNR_STNLM_EDGE_THD0;
  rTNR_HW.TNR_STNLM_3.bits.TNR_STNLM_EDGE_THD1 = rTNR_SW.TNR_STNLM_EDGE_THD1;
  rTNR_HW.TNR_STNLM_3.bits.TNR_STNLM_EDGE_RATE0 = rTNR_SW.TNR_STNLM_EDGE_RATE0;
  rTNR_HW.TNR_STNLM_4.bits.TNR_STNLM_EDGE_RATE1 = rTNR_SW.TNR_STNLM_EDGE_RATE1;
  // Slope
  int TNR_STNLM_EDGE_RATE1_SLOPE_TEMP =
      MAX(rTNR_HW.TNR_STNLM_3.bits.TNR_STNLM_EDGE_THD1 -
              rTNR_HW.TNR_STNLM_3.bits.TNR_STNLM_EDGE_THD0,
          1);
  rTNR_HW.TNR_DIV_INV2.bits.TNR_STNLM_EDGE_RATE1_SLOPE =
      (1024 * (rTNR_HW.TNR_STNLM_4.bits.TNR_STNLM_EDGE_RATE1 -
               rTNR_HW.TNR_STNLM_3.bits.TNR_STNLM_EDGE_RATE0) +
       (TNR_STNLM_EDGE_RATE1_SLOPE_TEMP >> 1)) /
      TNR_STNLM_EDGE_RATE1_SLOPE_TEMP;
  rTNR_HW.TNR_STNLM_STD.bits.TNR_STNLM_STD_THD0_Y =
      rTNR_SW.TNR_STNLM_STD_THD0_Y;
  rTNR_HW.TNR_STNLM_STD.bits.TNR_STNLM_STD_THD1_Y =
      rTNR_SW.TNR_STNLM_STD_THD1_Y;
  rTNR_HW.TNR_STNLM_STD.bits.TNR_STNLM_STD_THD0_C =
      rTNR_SW.TNR_STNLM_STD_THD0_C;
  rTNR_HW.TNR_STNLM_STD.bits.TNR_STNLM_STD_THD1_C =
      rTNR_SW.TNR_STNLM_STD_THD1_C;

  // Slope
  int TNR_STNLM_STD_SLOPE_Y_TEMP =
      MAX(rTNR_HW.TNR_STNLM_STD.bits.TNR_STNLM_STD_THD1_Y -
              rTNR_HW.TNR_STNLM_STD.bits.TNR_STNLM_STD_THD0_Y,
          1);
  rTNR_HW.TNR_STNLM_STD_SLOPE.bits.TNR_STNLM_STD_SLOPE_Y =
      (1024 * 16 + (TNR_STNLM_STD_SLOPE_Y_TEMP >> 1)) /
      TNR_STNLM_STD_SLOPE_Y_TEMP;
  int TNR_STNLM_STD_SLOPE_C_TEMP =
      MAX(rTNR_HW.TNR_STNLM_STD.bits.TNR_STNLM_STD_THD1_C -
              rTNR_HW.TNR_STNLM_STD.bits.TNR_STNLM_STD_THD0_C,
          1);
  rTNR_HW.TNR_STNLM_STD_SLOPE.bits.TNR_STNLM_STD_SLOPE_C =
      (1024 * 16 + (TNR_STNLM_STD_SLOPE_C_TEMP >> 1)) /
      TNR_STNLM_STD_SLOPE_C_TEMP;

  rTNR_HW.TNR_STNLM_5.bits.TNR_STNLM_BM_MUL_MIN = rTNR_SW.TNR_STNLM_BM_MUL_MIN;
  rTNR_HW.TNR_STNLM_5.bits.TNR_STNLM_BM_MUL_MAX = rTNR_SW.TNR_STNLM_BM_MUL_MAX;

  int STNLM_NN_SCALE;
  rTNR_HW.TNR_STNLM_5.bits.TNR_STNLM_BM_ARRAY_00 =
      rTNR_SW.TNR_STNLM_BM_ARRAY_00;
  rTNR_HW.TNR_STNLM_5.bits.TNR_STNLM_BM_ARRAY_01 =
      rTNR_SW.TNR_STNLM_BM_ARRAY_01;
  rTNR_HW.TNR_STNLM_6.bits.TNR_STNLM_BM_ARRAY_11 =
      rTNR_SW.TNR_STNLM_BM_ARRAY_11;
  rTNR_HW.TNR_STNLM_6.bits.TNR_STNLM_BM_ARRAY_02 =
      rTNR_SW.TNR_STNLM_BM_ARRAY_02;
  rTNR_HW.TNR_STNLM_6.bits.TNR_STNLM_BM_ARRAY_12 =
      rTNR_SW.TNR_STNLM_BM_ARRAY_12;
  rTNR_HW.TNR_STNLM_6.bits.TNR_STNLM_BM_ARRAY_22 =
      rTNR_SW.TNR_STNLM_BM_ARRAY_22;

  STNLM_NN_SCALE = rTNR_SW.TNR_STNLM_NN_SCALE;
  rTNR_HW.TNR_STNLM_FILTERING.bits.TNR_STNLM_NN_Y =
      scale_index <= STNLM_NN_SCALE ? 0
                                    : 1;  // Non-local mean : nearest-neighbour
  rTNR_HW.TNR_STNLM_FILTERING.bits.TNR_STNLM_NN_C =
      scale_index <= STNLM_NN_SCALE ? 0
                                    : 1;  // Non-local mean : nearest-neighbour
  rTNR_HW.TNR_STNLM_FILTERING.bits.TNR_STNLM_NN_Y =
      0;  // rTNR_SW.TNR_STNLM_NN_Y;
  rTNR_HW.TNR_STNLM_FILTERING.bits.TNR_STNLM_NN_C =
      0;  // rTNR_SW.TNR_STNLM_NN_C;
  rTNR_HW.TNR_STNLM_FILTERING.bits.TNR_STNLM_CANDIDATE =
      rTNR_SW.TNR_STNLM_CANDIDATE;
  rTNR_HW.TNR_STNLM_FILTERING.bits.TNR_STNLM_BM_SHIFT =
      rTNR_SW.TNR_STNLM_BM_SHIFT;
  rTNR_HW.TNR_STNLM_FILTERING.bits.TNR_STNLM_33 = rTNR_SW.TNR_STNLM_33;
  rTNR_HW.TNR_STNLM_FILTERING.bits.TNR_STNLM_LUMA_MODE =
      rTNR_SW.TNR_STNLM_LUMA_MODE;
  rTNR_HW.TNR_STNLM_FILTERING.bits.TNR_STNLM_EDGE_MODE =
      rTNR_SW.TNR_STNLM_EDGE_MODE;
  rTNR_HW.TNR_STNLM_FILTERING.bits.TNR_STNLM_EDGE_INVS =
      rTNR_SW.TNR_STNLM_EDGE_INVS;
  rTNR_HW.TNR_STNLM_NOISE_0.bits.TNR_STNLM_NOISE_EN =
      rTNR_SW.TNR_STNLM_NOISE_EN;
  rTNR_HW.TNR_STNLM_NOISE_0.bits.TNR_STNLM_NOISE_SLOPE =
      0;  // rTNR_SW.TNR_STNLM_NOISE_SLOPE;
  rTNR_HW.TNR_STNLM_NOISE_1.bits.TNR_STNLM_NOISE_T0 =
      rTNR_SW.TNR_STNLM_NOISE_T0;
  rTNR_HW.TNR_STNLM_NOISE_1.bits.TNR_STNLM_NOISE_V0 =
      rTNR_SW.TNR_STNLM_NOISE_V0;
  rTNR_HW.TNR_STNLM_HIGH_0.bits.TNR_STNLM_HIGH_MODE =
      rTNR_SW.TNR_STNLM_HIGH_MODE;
  rTNR_HW.TNR_STNLM_HIGH_0.bits.TNR_STNLM_HIGH_SHIFT =
      rTNR_SW.TNR_STNLM_HIGH_SHIFT;
  rTNR_HW.TNR_STNLM_HIGH_0.bits.TNR_STNLM_HIGH_RATE1_SLOPE =
      0;  // rTNR_SW.TNR_STNLM_HIGH_RATE1_SLOPE;
  rTNR_HW.TNR_STNLM_HIGH_1.bits.TNR_STNLM_HIGH_THD0 =
      rTNR_SW.TNR_STNLM_HIGH_THD0;
  rTNR_HW.TNR_STNLM_HIGH_1.bits.TNR_STNLM_HIGH_THD1 =
      rTNR_SW.TNR_STNLM_HIGH_THD1;
  rTNR_HW.TNR_STNLM_HIGH_1.bits.TNR_STNLM_HIGH_RATE0 =
      rTNR_SW.TNR_STNLM_HIGH_RATE0;
  rTNR_HW.TNR_STNLM_HIGH_1.bits.TNR_STNLM_HIGH_RATE1 =
      rTNR_SW.TNR_STNLM_HIGH_RATE1;
  rTNR_HW.TNR_STNLM_SIGN_0.bits.TNR_STNLM_SIGN_RATE1_SLOPE =
      0;  // rTNR_SW.TNR_STNLM_SIGN_RATE1_SLOPE;
  rTNR_HW.TNR_STNLM_SIGN_1.bits.TNR_STNLM_SIGN_THD0 =
      rTNR_SW.TNR_STNLM_SIGN_THD0;
  rTNR_HW.TNR_STNLM_SIGN_1.bits.TNR_STNLM_SIGN_THD1 =
      rTNR_SW.TNR_STNLM_SIGN_THD1;
  rTNR_HW.TNR_STNLM_SIGN_1.bits.TNR_STNLM_SIGN_RATE0 =
      rTNR_SW.TNR_STNLM_SIGN_RATE0;
  rTNR_HW.TNR_STNLM_SIGN_1.bits.TNR_STNLM_SIGN_RATE1 =
      rTNR_SW.TNR_STNLM_SIGN_RATE1;

  // Frequency adjustment

  // Fallback mixing

  // Fallback mixing
  if (scale_index == 0)
    rTNR_HW.TNR_FALLBACK.bits.TNR_FM_RATE_DFT = rTNR_SW.TNR_FM_RATE_DFT_S0;
  else if (scale_index == 1)
    rTNR_HW.TNR_FALLBACK.bits.TNR_FM_RATE_DFT = rTNR_SW.TNR_FM_RATE_DFT_S1;
  else if (scale_index == 2)
    rTNR_HW.TNR_FALLBACK.bits.TNR_FM_RATE_DFT = rTNR_SW.TNR_FM_RATE_DFT_S2;
  else if (scale_index == 3)
    rTNR_HW.TNR_FALLBACK.bits.TNR_FM_RATE_DFT = rTNR_SW.TNR_FM_RATE_DFT_S3;
  else if (scale_index == 4)
    rTNR_HW.TNR_FALLBACK.bits.TNR_FM_RATE_DFT = rTNR_SW.TNR_FM_RATE_DFT_S4;
  else
    rTNR_HW.TNR_FALLBACK.bits.TNR_FM_RATE_DFT = rTNR_SW.TNR_FM_RATE_DFT_S5;
  rTNR_HW.TNR_FALLBACK.bits.TNR_FM_ALPHA_EN = rTNR_SW.TNR_FM_ALPHA_EN;
  rTNR_HW.TNR_FALLBACK.bits.TNR_FM_EDGE_EN = rTNR_SW.TNR_FM_EDGE_EN;
  rTNR_HW.TNR_FALLBACK.bits.TNR_FM_EDGE_MODE = rTNR_SW.TNR_FM_EDGE_MODE;
  // ----------------------------------------------------------------

  // ITUNE
  // rTNR_HW.TNR_ITUNE_CTRL.bits.TNR_ITUNE_INK = rTNR_SW.TNR_ITUNE_INK;
  // rTNR_HW.TNR_ITUNE_CTRL.bits.TNR_ITUNE_MAP = rTNR_SW.TNR_ITUNE_MAP;
  // rTNR_HW.TNR_ITUNE_CTRL.bits.TNR_ITUNE_IN1 = rTNR_SW.TNR_ITUNE_IN1;
  // rTNR_HW.TNR_ITUNE_CTRL.bits.TNR_ITUNE_IN2 = rTNR_SW.TNR_ITUNE_IN2;
  // rTNR_HW.TNR_ITUNE_CTRL.bits.TNR_ITUNE_OUT = rTNR_SW.TNR_ITUNE_OUT;
  // rTNR_HW.TNR_ITUNE_CTRL.bits.TNR_ITUNE_V35 = 0;
  // TOFIX
  // TNR_ITUNE_FW_1
  // TNR_ITUNE_FW_2
}  // TNR_SW2HW_MFNR
}  // namespace NSIspTuning
