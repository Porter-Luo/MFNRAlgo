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

#define LOG_TAG "tnc_interpreter"

#ifndef ENABLE_MY_LOG
#define ENABLE_MY_LOG (1)
#endif

#include <aaahal/source/Hal3A/utils/property_utils.h>
#include <isphalimp/utils/Properties.h>  // mtk::isphal::GET_PROP
#include <stdlib.h>
// #include <cutils/log.h>
#include <aaa_log.h>
#include <aaa_types.h>
#include <camera_custom_nvram.h>
#include <math.h>
#include <tnc_interpreter.h>
#include <utilSystrace.h>

#include <isp_fw_interpreter/common/log_util.h>
#include <mtkcam-interfaces/utils/debug/Properties.h>

#define TNC_INTERP_LOG(fmt, ...) INTERPRETER_LOG(fmt, ##__VA_ARGS__);
#define TNC_INTERP_LOG_IF(cond, ...) \
  do {                               \
    if ((cond)) {                    \
      TNC_INTERP_LOG(__VA_ARGS__);   \
    }                                \
  } while (0)
namespace mtk {
namespace isphal {
namespace v1_0 {

void pack_tncs2reg(tnc2_tncs_main_out* fw_output,  // input
                   mtk_img_uapi_regmap_raw_tncs* pTNCS_Reg,
                   mtk_img_uapi_tncs_param_prot* pTNCS_Param) {
  MINT32 bLogEnable = 0;
  bLogEnable = mtk::isphal::GET_PROP("vendor.debug.tnc_interpreter.log.enable",
                0);
  TNC_INTERP_LOG_IF(bLogEnable, "print pack_tncs2reg macro bLogEnable:%d\n",
                    bLogEnable);

  pTNCS_Reg->TNCS_GTMS_DRZS1N_OUT.val =
      fw_output->TNCS_GTMS_DRZS1N_OUT_HT << 10 |
      fw_output->TNCS_GTMS_DRZS1N_OUT_WD << 21;
  TNC_INTERP_LOG_IF(
      bLogEnable, "[%s] gtms_drzs1n_out:%x [%d %d]\n", __FUNCTION__,
      pTNCS_Reg->TNCS_GTMS_DRZS1N_OUT.val,
      pTNCS_Reg->TNCS_GTMS_DRZS1N_OUT.bits.TNCS_GTMS_DRZS1N_OUT_WD,
      pTNCS_Reg->TNCS_GTMS_DRZS1N_OUT.bits.TNCS_GTMS_DRZS1N_OUT_HT);

  pTNCS_Reg->TNCS_GTMS_SLM_DRZS1N_OUT.val =
      fw_output->TNCS_GTMS_SLM_DRZS1N_OUT_HT << 10 |
      fw_output->TNCS_GTMS_SLM_DRZS1N_OUT_WD << 21;
  TNC_INTERP_LOG_IF(
      bLogEnable, "[%s] gtms_slm_drzs1n_out:%x [%d %d]\n", __FUNCTION__,
      pTNCS_Reg->TNCS_GTMS_SLM_DRZS1N_OUT.val,
      pTNCS_Reg->TNCS_GTMS_SLM_DRZS1N_OUT.bits.TNCS_GTMS_SLM_DRZS1N_OUT_WD,
      pTNCS_Reg->TNCS_GTMS_SLM_DRZS1N_OUT.bits.TNCS_GTMS_SLM_DRZS1N_OUT_HT);

  pTNCS_Reg->TNCS_GTMS_HIST.val =
      fw_output->TNCS_GTMS_CCUB << 5 |
      fw_output->TNCS_GTMS_CCLB << 17 |
      fw_output->TNCS_GTMS_HIST_Y_DOMAIN << 29 |
      fw_output->TNCS_GTMS_HIST_X_DOMAIN << 30;
  TNC_INTERP_LOG_IF(bLogEnable, "[%s] TNCS_GTMS_HIST:%x [%d %d %d %d]\n",
                    __FUNCTION__, pTNCS_Reg->TNCS_GTMS_HIST.val,
                    pTNCS_Reg->TNCS_GTMS_HIST.bits.TNCS_GTMS_HIST_X_DOMAIN,
                    pTNCS_Reg->TNCS_GTMS_HIST.bits.TNCS_GTMS_HIST_Y_DOMAIN,
                    pTNCS_Reg->TNCS_GTMS_HIST.bits.TNCS_GTMS_CCLB,
                    pTNCS_Reg->TNCS_GTMS_HIST.bits.TNCS_GTMS_CCUB);

  pTNCS_Reg->TNCS_BCES_DRZS1N_OUT.val =
      fw_output->TNCS_BCES_DRZS1N_OUT_HT << 4 |
      fw_output->TNCS_BCES_DRZS1N_OUT_WD << 18;
  TNC_INTERP_LOG_IF(
      bLogEnable, "[%s] TNCS_BCES_DRZS1N_OUT:%x [%d %d]\n", __FUNCTION__,
      pTNCS_Reg->TNCS_BCES_DRZS1N_OUT.val,
      pTNCS_Reg->TNCS_BCES_DRZS1N_OUT.bits.TNCS_BCES_DRZS1N_OUT_WD,
      pTNCS_Reg->TNCS_BCES_DRZS1N_OUT.bits.TNCS_BCES_DRZS1N_OUT_HT);

  pTNCS_Reg->TNCS_BCES_HIST.val =
      fw_output->TNCS_BCES_HIST_DOMAIN << 30;
  TNC_INTERP_LOG_IF(bLogEnable, "[%s] TNCS_BCES_HIST:%x [%d]\n", __FUNCTION__,
                    pTNCS_Reg->TNCS_BCES_HIST.val,
                    pTNCS_Reg->TNCS_BCES_HIST.bits.TNCS_BCES_HIST_DOMAIN);

  pTNCS_Reg->TNCS_BCES_FLAT_HOR_VAR_A.val =
      fw_output->TNCS_BCES_FLAT_HOR_VAR_TH2 << 2 |
      fw_output->TNCS_BCES_FLAT_HOR_VAR_TH1 << 12 |
      fw_output->TNCS_BCES_FLAT_HOR_VAR_TH0 << 22;
  TNC_INTERP_LOG_IF(
      bLogEnable, "[%s] TNCS_BCES_FLAT_HOR_VAR_A:%x [%d %d %d]\n", __FUNCTION__,
      pTNCS_Reg->TNCS_BCES_FLAT_HOR_VAR_A.val,
      pTNCS_Reg->TNCS_BCES_FLAT_HOR_VAR_A.bits.TNCS_BCES_FLAT_HOR_VAR_TH0,
      pTNCS_Reg->TNCS_BCES_FLAT_HOR_VAR_A.bits.TNCS_BCES_FLAT_HOR_VAR_TH1,
      pTNCS_Reg->TNCS_BCES_FLAT_HOR_VAR_A.bits.TNCS_BCES_FLAT_HOR_VAR_TH2);

  pTNCS_Reg->TNCS_BCES_FLAT_HOR_VAR_B.val =
      fw_output->TNCS_BCES_FLAT_HOR_VAR_TH5 << 2 |
      fw_output->TNCS_BCES_FLAT_HOR_VAR_TH4 << 12 |
      fw_output->TNCS_BCES_FLAT_HOR_VAR_TH3 << 22;
  TNC_INTERP_LOG_IF(
      bLogEnable, "[%s] TNCS_BCES_FLAT_HOR_VAR_B:%x [%d %d %d]\n", __FUNCTION__,
      pTNCS_Reg->TNCS_BCES_FLAT_HOR_VAR_B.val,
      pTNCS_Reg->TNCS_BCES_FLAT_HOR_VAR_B.bits.TNCS_BCES_FLAT_HOR_VAR_TH3,
      pTNCS_Reg->TNCS_BCES_FLAT_HOR_VAR_B.bits.TNCS_BCES_FLAT_HOR_VAR_TH4,
      pTNCS_Reg->TNCS_BCES_FLAT_HOR_VAR_B.bits.TNCS_BCES_FLAT_HOR_VAR_TH5);

  pTNCS_Reg->TNCS_BCES_FLAT_HOR_VAR_C.val =
      fw_output->TNCS_BCES_FLAT_HOR_VAR_TH7 << 12 |
      fw_output->TNCS_BCES_FLAT_HOR_VAR_TH6 << 22;
  TNC_INTERP_LOG_IF(
      bLogEnable, "[%s] TNCS_BCES_FLAT_HOR_VAR_C:%x [%d %d]\n", __FUNCTION__,
      pTNCS_Reg->TNCS_BCES_FLAT_HOR_VAR_C.val,
      pTNCS_Reg->TNCS_BCES_FLAT_HOR_VAR_C.bits.TNCS_BCES_FLAT_HOR_VAR_TH6,
      pTNCS_Reg->TNCS_BCES_FLAT_HOR_VAR_C.bits.TNCS_BCES_FLAT_HOR_VAR_TH7);

  pTNCS_Reg->TNCS_BCES_FLAT_APL_DIFF.val =
      fw_output->TNCS_BCES_FLAT_VER_APL_DIFF_SLP << 16 |
      fw_output->TNCS_BCES_FLAT_VER_APL_DIFF_TH << 24;
  TNC_INTERP_LOG_IF(
      bLogEnable, "[%s] TNCS_BCES_FLAT_APL_DIFF:%x [%d %d]\n", __FUNCTION__,
      pTNCS_Reg->TNCS_BCES_FLAT_APL_DIFF.val,
      pTNCS_Reg->TNCS_BCES_FLAT_APL_DIFF.bits.TNCS_BCES_FLAT_VER_APL_DIFF_TH,
      pTNCS_Reg->TNCS_BCES_FLAT_APL_DIFF.bits.TNCS_BCES_FLAT_VER_APL_DIFF_SLP);

  pTNCS_Reg->TNCS_BCES_FLAT_APL_LINE.val =
      fw_output->TNCS_BCES_FLAT_VER_WGT << 1 |
      fw_output->TNCS_BCES_FLAT_VER_LINE_LNGTH_SLP << 5 |
      fw_output->TNCS_BCES_FLAT_VER_LINE_LNGTH_TH << 18;
  TNC_INTERP_LOG_IF(
      bLogEnable, "[%s] TNCS_BCES_FLAT_APL_LINE:%x [%d %d %d]\n", __FUNCTION__,
      pTNCS_Reg->TNCS_BCES_FLAT_APL_LINE.val,
      pTNCS_Reg->TNCS_BCES_FLAT_APL_LINE.bits.TNCS_BCES_FLAT_VER_LINE_LNGTH_TH,
      pTNCS_Reg->TNCS_BCES_FLAT_APL_LINE.bits.TNCS_BCES_FLAT_VER_LINE_LNGTH_SLP,
      pTNCS_Reg->TNCS_BCES_FLAT_APL_LINE.bits.TNCS_BCES_FLAT_VER_WGT);

  pTNCS_Reg->TNCS_BCES_COLOR_SKIN_RG.val =
      fw_output->TNCS_BCES_COLOR_RG_SLP_S << 12 |
      fw_output->TNCS_BCES_COLOR_RG_HI_S << 16 |
      fw_output->TNCS_BCES_COLOR_RG_LO_S << 24;
  TNC_INTERP_LOG_IF(
      bLogEnable, "[%s] TNCS_BCES_COLOR_SKIN_RG:%x [%d %d %d]\n", __FUNCTION__,
      pTNCS_Reg->TNCS_BCES_COLOR_SKIN_RG.val,
      pTNCS_Reg->TNCS_BCES_COLOR_SKIN_RG.bits.TNCS_BCES_COLOR_RG_LO_S,
      pTNCS_Reg->TNCS_BCES_COLOR_SKIN_RG.bits.TNCS_BCES_COLOR_RG_HI_S,
      pTNCS_Reg->TNCS_BCES_COLOR_SKIN_RG.bits.TNCS_BCES_COLOR_RG_SLP_S);

  pTNCS_Reg->TNCS_BCES_COLOR_SKIN_BG.val =
      fw_output->TNCS_BCES_COLOR_BG_SLP_S << 12 |
      fw_output->TNCS_BCES_COLOR_BG_HI_S << 16 |
      fw_output->TNCS_BCES_COLOR_BG_LO_S << 24;
  TNC_INTERP_LOG_IF(
      bLogEnable, "[%s] TNCS_BCES_COLOR_SKIN_BG:%x [%d %d %d]\n", __FUNCTION__,
      pTNCS_Reg->TNCS_BCES_COLOR_SKIN_BG.val,
      pTNCS_Reg->TNCS_BCES_COLOR_SKIN_BG.bits.TNCS_BCES_COLOR_BG_LO_S,
      pTNCS_Reg->TNCS_BCES_COLOR_SKIN_BG.bits.TNCS_BCES_COLOR_BG_HI_S,
      pTNCS_Reg->TNCS_BCES_COLOR_SKIN_BG.bits.TNCS_BCES_COLOR_BG_SLP_S);

  pTNCS_Reg->TNCS_BCES_COLOR_SKIN_RB.val =
      fw_output->TNCS_BCES_COLOR_RB_SLP_S << 12 |
      fw_output->TNCS_BCES_COLOR_RB_HI_S << 16 |
      fw_output->TNCS_BCES_COLOR_RB_LO_S << 24;
  TNC_INTERP_LOG_IF(
      bLogEnable, "[%s] TNCS_BCES_COLOR_SKIN_RB:%x [%d %d %d]\n", __FUNCTION__,
      pTNCS_Reg->TNCS_BCES_COLOR_SKIN_RB.val,
      pTNCS_Reg->TNCS_BCES_COLOR_SKIN_RB.bits.TNCS_BCES_COLOR_RB_LO_S,
      pTNCS_Reg->TNCS_BCES_COLOR_SKIN_RB.bits.TNCS_BCES_COLOR_RB_HI_S,
      pTNCS_Reg->TNCS_BCES_COLOR_SKIN_RB.bits.TNCS_BCES_COLOR_RB_SLP_S);

  pTNCS_Reg->TNCS_BCES_COLOR_SKIN_G.val =
      fw_output->TNCS_BCES_COLOR_G_SLP_S << 12 |
      fw_output->TNCS_BCES_COLOR_G_HI_S << 16 |
      fw_output->TNCS_BCES_COLOR_G_LO_S << 24;
  TNC_INTERP_LOG_IF(
      bLogEnable, "[%s] TNCS_BCES_COLOR_SKIN_G:%x [%d %d %d]\n", __FUNCTION__,
      pTNCS_Reg->TNCS_BCES_COLOR_SKIN_G.val,
      pTNCS_Reg->TNCS_BCES_COLOR_SKIN_G.bits.TNCS_BCES_COLOR_G_LO_S,
      pTNCS_Reg->TNCS_BCES_COLOR_SKIN_G.bits.TNCS_BCES_COLOR_G_HI_S,
      pTNCS_Reg->TNCS_BCES_COLOR_SKIN_G.bits.TNCS_BCES_COLOR_G_SLP_S);

  pTNCS_Reg->TNCS_BCES_COLOR_GREEN_RG.val =
      fw_output->TNCS_BCES_COLOR_RG_SLP_G << 12 |
      fw_output->TNCS_BCES_COLOR_RG_HI_G << 16 |
      fw_output->TNCS_BCES_COLOR_RG_LO_G << 24;
  TNC_INTERP_LOG_IF(
      bLogEnable, "[%s] TNCS_BCES_COLOR_GREEN_RG:%x [%d %d %d]\n", __FUNCTION__,
      pTNCS_Reg->TNCS_BCES_COLOR_GREEN_RG.val,
      pTNCS_Reg->TNCS_BCES_COLOR_GREEN_RG.bits.TNCS_BCES_COLOR_RG_LO_G,
      pTNCS_Reg->TNCS_BCES_COLOR_GREEN_RG.bits.TNCS_BCES_COLOR_RG_HI_G,
      pTNCS_Reg->TNCS_BCES_COLOR_GREEN_RG.bits.TNCS_BCES_COLOR_RG_SLP_G);

  pTNCS_Reg->TNCS_BCES_COLOR_GREEN_BG.val =
      fw_output->TNCS_BCES_COLOR_BG_SLP_G << 12 |
      fw_output->TNCS_BCES_COLOR_BG_HI_G << 16 |
      fw_output->TNCS_BCES_COLOR_BG_LO_G << 24;
  TNC_INTERP_LOG_IF(
      bLogEnable, "[%s] TNCS_BCES_COLOR_GREEN_BG:%x [%d %d %d]\n", __FUNCTION__,
      pTNCS_Reg->TNCS_BCES_COLOR_GREEN_BG.val,
      pTNCS_Reg->TNCS_BCES_COLOR_GREEN_BG.bits.TNCS_BCES_COLOR_BG_LO_G,
      pTNCS_Reg->TNCS_BCES_COLOR_GREEN_BG.bits.TNCS_BCES_COLOR_BG_HI_G,
      pTNCS_Reg->TNCS_BCES_COLOR_GREEN_BG.bits.TNCS_BCES_COLOR_BG_SLP_G);

  pTNCS_Reg->TNCS_BCES_COLOR_GREEN_RB.val =
      fw_output->TNCS_BCES_COLOR_RB_SLP_G << 12 |
      fw_output->TNCS_BCES_COLOR_RB_HI_G << 16 |
      fw_output->TNCS_BCES_COLOR_RB_LO_G << 24;
  TNC_INTERP_LOG_IF(
      bLogEnable, "[%s] TNCS_BCES_COLOR_GREEN_RB:%x [%d %d %d]\n", __FUNCTION__,
      pTNCS_Reg->TNCS_BCES_COLOR_GREEN_RB.val,
      pTNCS_Reg->TNCS_BCES_COLOR_GREEN_RB.bits.TNCS_BCES_COLOR_RB_LO_G,
      pTNCS_Reg->TNCS_BCES_COLOR_GREEN_RB.bits.TNCS_BCES_COLOR_RB_HI_G,
      pTNCS_Reg->TNCS_BCES_COLOR_GREEN_RB.bits.TNCS_BCES_COLOR_RB_SLP_G);

  pTNCS_Reg->TNCS_BCES_COLOR_GREEN_G.val =
      fw_output->TNCS_BCES_COLOR_G_SLP_G << 12 |
      fw_output->TNCS_BCES_COLOR_G_HI_G << 16 |
      fw_output->TNCS_BCES_COLOR_G_LO_G << 24;
  TNC_INTERP_LOG_IF(
      bLogEnable, "[%s] TNCS_BCES_COLOR_GREEN_G:%x [%d %d %d]\n", __FUNCTION__,
      pTNCS_Reg->TNCS_BCES_COLOR_GREEN_G.val,
      pTNCS_Reg->TNCS_BCES_COLOR_GREEN_G.bits.TNCS_BCES_COLOR_G_LO_G,
      pTNCS_Reg->TNCS_BCES_COLOR_GREEN_G.bits.TNCS_BCES_COLOR_G_HI_G,
      pTNCS_Reg->TNCS_BCES_COLOR_GREEN_G.bits.TNCS_BCES_COLOR_G_SLP_G);

  pTNCS_Reg->TNCS_BCES_BLK_NUM_SW.val =
      fw_output->TNCS_BCES_BLK_Y_NUM << 24 |
      fw_output->TNCS_BCES_BLK_X_NUM << 28;
  TNC_INTERP_LOG_IF(bLogEnable, "[%s] TNCS_BCES_BLK_NUM_SW:%x [%d %d]\n",
                    __FUNCTION__, pTNCS_Reg->TNCS_BCES_BLK_NUM_SW.val,
                    pTNCS_Reg->TNCS_BCES_BLK_NUM_SW.bits.TNCS_BCES_BLK_X_NUM,
                    pTNCS_Reg->TNCS_BCES_BLK_NUM_SW.bits.TNCS_BCES_BLK_Y_NUM);

  // Size Part
  pTNCS_Param->tncs_itune_gtms_crop_en = fw_output->TNCS_ITUNE_GTMS_CROP_EN;
  pTNCS_Param->tncs_itune_gtms_crop_int_xstart =
      fw_output->TNCS_ITUNE_GTMS_CROP_INT_XSTART;
  pTNCS_Param->tncs_itune_gtms_crop_sub_xstart =
      fw_output->TNCS_ITUNE_GTMS_CROP_SUB_XSTART;
  pTNCS_Param->tncs_itune_gtms_crop_int_ystart =
      fw_output->TNCS_ITUNE_GTMS_CROP_INT_YSTART;
  pTNCS_Param->tncs_itune_gtms_crop_sub_ystart =
      fw_output->TNCS_ITUNE_GTMS_CROP_SUB_YSTART;
  pTNCS_Param->tncs_itune_gtms_crop_wd = fw_output->TNCS_ITUNE_GTMS_CROP_WD;
  pTNCS_Param->tncs_itune_gtms_crop_ht = fw_output->TNCS_ITUNE_GTMS_CROP_HT;
  TNC_INTERP_LOG_IF(bLogEnable, "[%s] itune_gtms_crop_en:%x [%d]\n",
                    __FUNCTION__, pTNCS_Param->tncs_itune_gtms_crop_en,
                    pTNCS_Param->tncs_itune_gtms_crop_en);
  TNC_INTERP_LOG_IF(bLogEnable, "[%s] itune_gtms_crop_int_xstart:%x [%d]\n",
                    __FUNCTION__, pTNCS_Param->tncs_itune_gtms_crop_int_xstart,
                    pTNCS_Param->tncs_itune_gtms_crop_int_xstart);
  TNC_INTERP_LOG_IF(bLogEnable, "[%s] itune_gtms_crop_sub_xstart:%x [%d]\n",
                    __FUNCTION__, pTNCS_Param->tncs_itune_gtms_crop_sub_xstart,
                    pTNCS_Param->tncs_itune_gtms_crop_sub_xstart);
  TNC_INTERP_LOG_IF(bLogEnable, "[%s] itune_gtms_crop_int_ystart:%x [%d]\n",
                    __FUNCTION__, pTNCS_Param->tncs_itune_gtms_crop_int_ystart,
                    pTNCS_Param->tncs_itune_gtms_crop_int_ystart);
  TNC_INTERP_LOG_IF(bLogEnable, "[%s] itune_gtms_crop_sub_ystart:%x [%d]\n",
                    __FUNCTION__, pTNCS_Param->tncs_itune_gtms_crop_sub_ystart,
                    pTNCS_Param->tncs_itune_gtms_crop_sub_ystart);
  TNC_INTERP_LOG_IF(bLogEnable, "[%s] itune_gtms_crop_wd:%x [%d]\n",
                    __FUNCTION__, pTNCS_Param->tncs_itune_gtms_crop_wd,
                    pTNCS_Param->tncs_itune_gtms_crop_wd);
  TNC_INTERP_LOG_IF(bLogEnable, "[%s] itune_gtms_crop_ht:%x [%d]\n",
                    __FUNCTION__, pTNCS_Param->tncs_itune_gtms_crop_ht,
                    pTNCS_Param->tncs_itune_gtms_crop_ht);

  pTNCS_Param->tncs_itune_gtms_slm_crop_en =
      fw_output->TNCS_ITUNE_GTMS_SLM_CROP_EN;
  pTNCS_Param->tncs_itune_gtms_slm_crop_int_xstart =
      fw_output->TNCS_ITUNE_GTMS_SLM_CROP_INT_XSTART;
  pTNCS_Param->tncs_itune_gtms_slm_crop_sub_xstart =
      fw_output->TNCS_ITUNE_GTMS_SLM_CROP_SUB_XSTART;
  pTNCS_Param->tncs_itune_gtms_slm_crop_int_ystart =
      fw_output->TNCS_ITUNE_GTMS_SLM_CROP_INT_YSTART;
  pTNCS_Param->tncs_itune_gtms_slm_crop_sub_ystart =
      fw_output->TNCS_ITUNE_GTMS_SLM_CROP_SUB_YSTART;
  pTNCS_Param->tncs_itune_gtms_slm_crop_wd =
      fw_output->TNCS_ITUNE_GTMS_SLM_CROP_WD;
  pTNCS_Param->tncs_itune_gtms_slm_crop_ht =
      fw_output->TNCS_ITUNE_GTMS_SLM_CROP_HT;
  TNC_INTERP_LOG_IF(bLogEnable, "[%s] itune_gtms_slm_crop_en:%x [%d]\n",
                    __FUNCTION__, pTNCS_Param->tncs_itune_gtms_slm_crop_en,
                    pTNCS_Param->tncs_itune_gtms_slm_crop_en);
  TNC_INTERP_LOG_IF(bLogEnable, "[%s] itune_gtms_slm_crop_int_xstart:%x [%d]\n",
                    __FUNCTION__,
                    pTNCS_Param->tncs_itune_gtms_slm_crop_int_xstart,
                    pTNCS_Param->tncs_itune_gtms_slm_crop_int_xstart);
  TNC_INTERP_LOG_IF(bLogEnable, "[%s] itune_gtms_slm_crop_sub_xstart:%x [%d]\n",
                    __FUNCTION__,
                    pTNCS_Param->tncs_itune_gtms_slm_crop_sub_xstart,
                    pTNCS_Param->tncs_itune_gtms_slm_crop_sub_xstart);
  TNC_INTERP_LOG_IF(bLogEnable, "[%s] itune_gtms_slm_crop_int_ystart:%x [%d]\n",
                    __FUNCTION__,
                    pTNCS_Param->tncs_itune_gtms_slm_crop_int_ystart,
                    pTNCS_Param->tncs_itune_gtms_slm_crop_int_ystart);
  TNC_INTERP_LOG_IF(bLogEnable, "[%s] itune_gtms_slm_crop_sub_ystart:%x [%d]\n",
                    __FUNCTION__,
                    pTNCS_Param->tncs_itune_gtms_slm_crop_sub_ystart,
                    pTNCS_Param->tncs_itune_gtms_slm_crop_sub_ystart);
  TNC_INTERP_LOG_IF(bLogEnable, "[%s] itune_gtms_slm_crop_wd:%x [%d]\n",
                    __FUNCTION__, pTNCS_Param->tncs_itune_gtms_slm_crop_wd,
                    pTNCS_Param->tncs_itune_gtms_slm_crop_wd);
  TNC_INTERP_LOG_IF(bLogEnable, "[%s] itune_gtms_slm_crop_ht:%x [%d]\n",
                    __FUNCTION__, pTNCS_Param->tncs_itune_gtms_slm_crop_ht,
                    pTNCS_Param->tncs_itune_gtms_slm_crop_ht);

  // NEW ADD
  pTNCS_Reg->TNCS_BCES_COLOR_SKIN_RG_1.val =
      fw_output->TNCS_BCES_COLOR_RG_SLP_S1 << 12 |
      fw_output->TNCS_BCES_COLOR_RG_HI_S1 << 16 |
      fw_output->TNCS_BCES_COLOR_RG_LO_S1 << 24;
  TNC_INTERP_LOG_IF(
      bLogEnable, "[%s] TNCS_BCES_COLOR_SKIN_RG_1:%x [%d %d %d]\n",
      __FUNCTION__, pTNCS_Reg->TNCS_BCES_COLOR_SKIN_RG_1.val,
      pTNCS_Reg->TNCS_BCES_COLOR_SKIN_RG_1.bits.TNCS_BCES_COLOR_RG_LO_S1,
      pTNCS_Reg->TNCS_BCES_COLOR_SKIN_RG_1.bits.TNCS_BCES_COLOR_RG_HI_S1,
      pTNCS_Reg->TNCS_BCES_COLOR_SKIN_RG_1.bits.TNCS_BCES_COLOR_RG_SLP_S1);

  pTNCS_Reg->TNCS_BCES_COLOR_SKIN_BG_1.val =
      fw_output->TNCS_BCES_COLOR_BG_SLP_S1 << 12 |
      fw_output->TNCS_BCES_COLOR_BG_HI_S1 << 16 |
      fw_output->TNCS_BCES_COLOR_BG_LO_S1 << 24;
  TNC_INTERP_LOG_IF(
      bLogEnable, "[%s] TNCS_BCES_COLOR_SKIN_BG_1:%x [%d %d %d]\n",
      __FUNCTION__, pTNCS_Reg->TNCS_BCES_COLOR_SKIN_BG_1.val,
      pTNCS_Reg->TNCS_BCES_COLOR_SKIN_BG_1.bits.TNCS_BCES_COLOR_BG_LO_S1,
      pTNCS_Reg->TNCS_BCES_COLOR_SKIN_BG_1.bits.TNCS_BCES_COLOR_BG_HI_S1,
      pTNCS_Reg->TNCS_BCES_COLOR_SKIN_BG_1.bits.TNCS_BCES_COLOR_BG_SLP_S1);

  pTNCS_Reg->TNCS_BCES_COLOR_SKIN_RB_1.val =
      fw_output->TNCS_BCES_COLOR_RB_SLP_S1 << 12 |
      fw_output->TNCS_BCES_COLOR_RB_HI_S1 << 16 |
      fw_output->TNCS_BCES_COLOR_RB_LO_S1 << 24;
  TNC_INTERP_LOG_IF(
      bLogEnable, "[%s] TNCS_BCES_COLOR_SKIN_RB_1:%x [%d %d %d]\n",
      __FUNCTION__, pTNCS_Reg->TNCS_BCES_COLOR_SKIN_RB_1.val,
      pTNCS_Reg->TNCS_BCES_COLOR_SKIN_RB_1.bits.TNCS_BCES_COLOR_RB_LO_S1,
      pTNCS_Reg->TNCS_BCES_COLOR_SKIN_RB_1.bits.TNCS_BCES_COLOR_RB_HI_S1,
      pTNCS_Reg->TNCS_BCES_COLOR_SKIN_RB_1.bits.TNCS_BCES_COLOR_RB_SLP_S1);

  pTNCS_Reg->TNCS_BCES_COLOR_SKIN_G_1.val =
      fw_output->TNCS_BCES_COLOR_CONF_TH_S1 << 2 |
      fw_output->TNCS_BCES_COLOR_G_SLP_S1 << 12 |
      fw_output->TNCS_BCES_COLOR_G_HI_S1 << 16 |
      fw_output->TNCS_BCES_COLOR_G_LO_S1 << 24;
  TNC_INTERP_LOG_IF(
      bLogEnable, "[%s] TNCS_BCES_COLOR_SKIN_G_1:%x [%d %d %d %d]\n",
      __FUNCTION__, pTNCS_Reg->TNCS_BCES_COLOR_SKIN_G_1.val,
      pTNCS_Reg->TNCS_BCES_COLOR_SKIN_G_1.bits.TNCS_BCES_COLOR_G_LO_S1,
      pTNCS_Reg->TNCS_BCES_COLOR_SKIN_G_1.bits.TNCS_BCES_COLOR_G_HI_S1,
      pTNCS_Reg->TNCS_BCES_COLOR_SKIN_G_1.bits.TNCS_BCES_COLOR_G_SLP_S1,
      pTNCS_Reg->TNCS_BCES_COLOR_SKIN_G_1.bits.TNCS_BCES_COLOR_CONF_TH_S1);

  pTNCS_Reg->TNCS_BCES_COLOR_SKIN_RG_2.val =
      fw_output->TNCS_BCES_COLOR_RG_SLP_S2 << 12 |
      fw_output->TNCS_BCES_COLOR_RG_HI_S2 << 16 |
      fw_output->TNCS_BCES_COLOR_RG_LO_S2 << 24;
  TNC_INTERP_LOG_IF(
      bLogEnable, "[%s] TNCS_BCES_COLOR_SKIN_RG_2:%x [%d %d %d]\n",
      __FUNCTION__, pTNCS_Reg->TNCS_BCES_COLOR_SKIN_RG_2.val,
      pTNCS_Reg->TNCS_BCES_COLOR_SKIN_RG_2.bits.TNCS_BCES_COLOR_RG_LO_S2,
      pTNCS_Reg->TNCS_BCES_COLOR_SKIN_RG_2.bits.TNCS_BCES_COLOR_RG_HI_S2,
      pTNCS_Reg->TNCS_BCES_COLOR_SKIN_RG_2.bits.TNCS_BCES_COLOR_RG_SLP_S2);

  pTNCS_Reg->TNCS_BCES_COLOR_SKIN_BG_2.val =
      fw_output->TNCS_BCES_COLOR_BG_SLP_S2 << 12 |
      fw_output->TNCS_BCES_COLOR_BG_HI_S2 << 16 |
      fw_output->TNCS_BCES_COLOR_BG_LO_S2 << 24;
  TNC_INTERP_LOG_IF(
      bLogEnable, "[%s] TNCS_BCES_COLOR_SKIN_BG_2:%x [%d %d %d]\n",
      __FUNCTION__, pTNCS_Reg->TNCS_BCES_COLOR_SKIN_BG_2.val,
      pTNCS_Reg->TNCS_BCES_COLOR_SKIN_BG_2.bits.TNCS_BCES_COLOR_BG_LO_S2,
      pTNCS_Reg->TNCS_BCES_COLOR_SKIN_BG_2.bits.TNCS_BCES_COLOR_BG_HI_S2,
      pTNCS_Reg->TNCS_BCES_COLOR_SKIN_BG_2.bits.TNCS_BCES_COLOR_BG_SLP_S2);

  pTNCS_Reg->TNCS_BCES_COLOR_SKIN_RB_2.val =
      fw_output->TNCS_BCES_COLOR_RB_SLP_S2 << 12 |
      fw_output->TNCS_BCES_COLOR_RB_HI_S2 << 16 |
      fw_output->TNCS_BCES_COLOR_RB_LO_S2 << 24;
  TNC_INTERP_LOG_IF(
      bLogEnable, "[%s] TNCS_BCES_COLOR_SKIN_RB_2:%x [%d %d %d]\n",
      __FUNCTION__, pTNCS_Reg->TNCS_BCES_COLOR_SKIN_RB_2.val,
      pTNCS_Reg->TNCS_BCES_COLOR_SKIN_RB_2.bits.TNCS_BCES_COLOR_RB_LO_S2,
      pTNCS_Reg->TNCS_BCES_COLOR_SKIN_RB_2.bits.TNCS_BCES_COLOR_RB_HI_S2,
      pTNCS_Reg->TNCS_BCES_COLOR_SKIN_RB_2.bits.TNCS_BCES_COLOR_RB_SLP_S2);

  pTNCS_Reg->TNCS_BCES_COLOR_SKIN_G_2.val =
      fw_output->TNCS_BCES_COLOR_CONF_TH_S2 << 2 |
      fw_output->TNCS_BCES_COLOR_G_SLP_S2 << 12 |
      fw_output->TNCS_BCES_COLOR_G_HI_S2 << 16 |
      fw_output->TNCS_BCES_COLOR_G_LO_S2 << 24;
  TNC_INTERP_LOG_IF(
      bLogEnable, "[%s] TNCS_BCES_COLOR_SKIN_G_2:%x [%d %d %d %d]\n",
      __FUNCTION__, pTNCS_Reg->TNCS_BCES_COLOR_SKIN_G_2.val,
      pTNCS_Reg->TNCS_BCES_COLOR_SKIN_G_2.bits.TNCS_BCES_COLOR_G_LO_S2,
      pTNCS_Reg->TNCS_BCES_COLOR_SKIN_G_2.bits.TNCS_BCES_COLOR_G_HI_S2,
      pTNCS_Reg->TNCS_BCES_COLOR_SKIN_G_2.bits.TNCS_BCES_COLOR_G_SLP_S2,
      pTNCS_Reg->TNCS_BCES_COLOR_SKIN_G_2.bits.TNCS_BCES_COLOR_CONF_TH_S2);

  pTNCS_Reg->TNCS_BCES_COLOR_SKIN_RG_3.val =
      fw_output->TNCS_BCES_COLOR_RG_SLP_S3 << 12 |
      fw_output->TNCS_BCES_COLOR_RG_HI_S3 << 16 |
      fw_output->TNCS_BCES_COLOR_RG_LO_S3 << 24;
  TNC_INTERP_LOG_IF(
      bLogEnable, "[%s] TNCS_BCES_COLOR_SKIN_RG_3:%x [%d %d %d]\n",
      __FUNCTION__, pTNCS_Reg->TNCS_BCES_COLOR_SKIN_RG_3.val,
      pTNCS_Reg->TNCS_BCES_COLOR_SKIN_RG_3.bits.TNCS_BCES_COLOR_RG_LO_S3,
      pTNCS_Reg->TNCS_BCES_COLOR_SKIN_RG_3.bits.TNCS_BCES_COLOR_RG_HI_S3,
      pTNCS_Reg->TNCS_BCES_COLOR_SKIN_RG_3.bits.TNCS_BCES_COLOR_RG_SLP_S3);

  pTNCS_Reg->TNCS_BCES_COLOR_SKIN_BG_3.val =
      fw_output->TNCS_BCES_COLOR_BG_SLP_S3 << 12 |
      fw_output->TNCS_BCES_COLOR_BG_HI_S3 << 16 |
      fw_output->TNCS_BCES_COLOR_BG_LO_S3 << 24;
  TNC_INTERP_LOG_IF(
      bLogEnable, "[%s] TNCS_BCES_COLOR_SKIN_BG_3:%x [%d %d %d]\n",
      __FUNCTION__, pTNCS_Reg->TNCS_BCES_COLOR_SKIN_BG_3.val,
      pTNCS_Reg->TNCS_BCES_COLOR_SKIN_BG_3.bits.TNCS_BCES_COLOR_BG_LO_S3,
      pTNCS_Reg->TNCS_BCES_COLOR_SKIN_BG_3.bits.TNCS_BCES_COLOR_BG_HI_S3,
      pTNCS_Reg->TNCS_BCES_COLOR_SKIN_BG_3.bits.TNCS_BCES_COLOR_BG_SLP_S3);

  pTNCS_Reg->TNCS_BCES_COLOR_SKIN_RB_3.val =
      fw_output->TNCS_BCES_COLOR_RB_SLP_S3 << 12 |
      fw_output->TNCS_BCES_COLOR_RB_HI_S3 << 16 |
      fw_output->TNCS_BCES_COLOR_RB_LO_S3 << 24;
  TNC_INTERP_LOG_IF(
      bLogEnable, "[%s] TNCS_BCES_COLOR_SKIN_RB_3:%x [%d %d %d]\n",
      __FUNCTION__, pTNCS_Reg->TNCS_BCES_COLOR_SKIN_RB_3.val,
      pTNCS_Reg->TNCS_BCES_COLOR_SKIN_RB_3.bits.TNCS_BCES_COLOR_RB_LO_S3,
      pTNCS_Reg->TNCS_BCES_COLOR_SKIN_RB_3.bits.TNCS_BCES_COLOR_RB_HI_S3,
      pTNCS_Reg->TNCS_BCES_COLOR_SKIN_RB_3.bits.TNCS_BCES_COLOR_RB_SLP_S3);

  pTNCS_Reg->TNCS_BCES_COLOR_SKIN_G_3.val =
      fw_output->TNCS_BCES_COLOR_CONF_TH_S3 << 2 |
      fw_output->TNCS_BCES_COLOR_G_SLP_S3 << 12 |
      fw_output->TNCS_BCES_COLOR_G_HI_S3 << 16 |
      fw_output->TNCS_BCES_COLOR_G_LO_S3 << 24;
  TNC_INTERP_LOG_IF(
      bLogEnable, "[%s] TNCS_BCES_COLOR_SKIN_G_3:%x [%d %d %d %d]\n",
      __FUNCTION__, pTNCS_Reg->TNCS_BCES_COLOR_SKIN_G_3.val,
      pTNCS_Reg->TNCS_BCES_COLOR_SKIN_G_3.bits.TNCS_BCES_COLOR_G_LO_S3,
      pTNCS_Reg->TNCS_BCES_COLOR_SKIN_G_3.bits.TNCS_BCES_COLOR_G_HI_S3,
      pTNCS_Reg->TNCS_BCES_COLOR_SKIN_G_3.bits.TNCS_BCES_COLOR_G_SLP_S3,
      pTNCS_Reg->TNCS_BCES_COLOR_SKIN_G_3.bits.TNCS_BCES_COLOR_CONF_TH_S3);

  pTNCS_Reg->TNCS_BCES_FD_START_SW_1.val =
      fw_output->TNCS_BCES_FD1_YSTART << 2 |
      fw_output->TNCS_BCES_FD1_XSTART << 18;
  TNC_INTERP_LOG_IF(
      bLogEnable, "[%s] TNCS_BCES_FD_START_SW_1:%x [%d %d]\n",
      __FUNCTION__, pTNCS_Reg->TNCS_BCES_FD_START_SW_1.val,
      pTNCS_Reg->TNCS_BCES_FD_START_SW_1.bits.TNCS_BCES_FD1_XSTART,
      pTNCS_Reg->TNCS_BCES_FD_START_SW_1.bits.TNCS_BCES_FD1_YSTART);

  pTNCS_Reg->TNCS_BCES_FD_END_SW_1.val =
      fw_output->TNCS_BCES_FD1_YEND << 2 |
      fw_output->TNCS_BCES_FD1_XEND << 18;
  TNC_INTERP_LOG_IF(
      bLogEnable, "[%s] TNCS_BCES_FD_END_SW_1:%x [%d %d]\n",
      __FUNCTION__, pTNCS_Reg->TNCS_BCES_FD_END_SW_1.val,
      pTNCS_Reg->TNCS_BCES_FD_END_SW_1.bits.TNCS_BCES_FD1_XEND,
      pTNCS_Reg->TNCS_BCES_FD_END_SW_1.bits.TNCS_BCES_FD1_YEND);

  pTNCS_Reg->TNCS_BCES_FD_START_SW_2.val =
      fw_output->TNCS_BCES_FD2_YSTART << 2 |
      fw_output->TNCS_BCES_FD2_XSTART << 18;
  TNC_INTERP_LOG_IF(
      bLogEnable, "[%s] TNCS_BCES_FD_START_SW_2:%x [%d %d]\n",
      __FUNCTION__, pTNCS_Reg->TNCS_BCES_FD_START_SW_2.val,
      pTNCS_Reg->TNCS_BCES_FD_START_SW_2.bits.TNCS_BCES_FD2_XSTART,
      pTNCS_Reg->TNCS_BCES_FD_START_SW_2.bits.TNCS_BCES_FD2_YSTART);

  pTNCS_Reg->TNCS_BCES_FD_END_SW_2.val =
      fw_output->TNCS_BCES_FD2_YEND << 2 |
      fw_output->TNCS_BCES_FD2_XEND << 18;
  TNC_INTERP_LOG_IF(
      bLogEnable, "[%s] TNCS_BCES_FD_END_SW_2:%x [%d %d]\n",
      __FUNCTION__, pTNCS_Reg->TNCS_BCES_FD_END_SW_2.val,
      pTNCS_Reg->TNCS_BCES_FD_END_SW_2.bits.TNCS_BCES_FD2_XEND,
      pTNCS_Reg->TNCS_BCES_FD_END_SW_2.bits.TNCS_BCES_FD2_YEND);

  pTNCS_Reg->TNCS_BCES_FD_START_SW_3.val =
      fw_output->TNCS_BCES_FD3_YSTART << 2 |
      fw_output->TNCS_BCES_FD3_XSTART << 18;
  TNC_INTERP_LOG_IF(
      bLogEnable, "[%s] TNCS_BCES_FD_START_SW_3:%x [%d %d]\n",
      __FUNCTION__, pTNCS_Reg->TNCS_BCES_FD_START_SW_3.val,
      pTNCS_Reg->TNCS_BCES_FD_START_SW_3.bits.TNCS_BCES_FD3_XSTART,
      pTNCS_Reg->TNCS_BCES_FD_START_SW_3.bits.TNCS_BCES_FD3_YSTART);

  pTNCS_Reg->TNCS_BCES_FD_END_SW_3.val =
      fw_output->TNCS_BCES_FD3_YEND << 2 |
      fw_output->TNCS_BCES_FD3_XEND << 18;
  TNC_INTERP_LOG_IF(
      bLogEnable, "[%s] TNCS_BCES_FD_END_SW_3:%x [%d %d]\n",
      __FUNCTION__, pTNCS_Reg->TNCS_BCES_FD_END_SW_3.val,
      pTNCS_Reg->TNCS_BCES_FD_END_SW_3.bits.TNCS_BCES_FD3_XEND,
      pTNCS_Reg->TNCS_BCES_FD_END_SW_3.bits.TNCS_BCES_FD3_YEND);
}

void pack_tnc2reg(tnc2_main_out* fw_output,                  // input
                  mtk_img_uapi_regmap_raw_tnc* pTNC_Reg) {  // output
  MINT32 bLogEnable = 0;
  bLogEnable = mtk::isphal::GET_PROP("vendor.debug.tnc_interpreter.log.enable",
                0);
  TNC_INTERP_LOG_IF(bLogEnable, "print pack_tnc2reg macro bLogEnable:%d\n",
                    bLogEnable);

  // module_en
  pTNC_Reg->TNC_MODULE_EN.val =
      fw_output->TNC_HFE_EN |
      fw_output->TNC_LME_EN << 1 |
      fw_output->TNC_BCE_EN << 2 |
      fw_output->TNC_GTM_EN << 3;
  TNC_INTERP_LOG_IF(
      bLogEnable, "[%s] module_en:%x [%d %d %d %d]\n", __FUNCTION__,
      pTNC_Reg->TNC_MODULE_EN.val,
      pTNC_Reg->TNC_MODULE_EN.bits.TNC_LME_EN,
      pTNC_Reg->TNC_MODULE_EN.bits.TNC_GTM_EN,
      pTNC_Reg->TNC_MODULE_EN.bits.TNC_HFE_EN,
      pTNC_Reg->TNC_MODULE_EN.bits.TNC_BCE_EN);

  // LME
  pTNC_Reg->TNC_LME_V_RNG.val =
      fw_output->TNC_LME_V_RNG4 |
      fw_output->TNC_LME_V_RNG3 << 8 |
      fw_output->TNC_LME_V_RNG2 << 16 |
      fw_output->TNC_LME_V_RNG1 << 24;
  TNC_INTERP_LOG_IF(bLogEnable, "[%s] TNC_LME_V_RNG:%x [%d %d %d %d]\n",
                    __FUNCTION__, pTNC_Reg->TNC_LME_V_RNG.val,
                    pTNC_Reg->TNC_LME_V_RNG.bits.TNC_LME_V_RNG1,
                    pTNC_Reg->TNC_LME_V_RNG.bits.TNC_LME_V_RNG2,
                    pTNC_Reg->TNC_LME_V_RNG.bits.TNC_LME_V_RNG3,
                    pTNC_Reg->TNC_LME_V_RNG.bits.TNC_LME_V_RNG4);

  pTNC_Reg->TNC_LME_H_RNG.val =
      fw_output->TNC_LME_H_RNG4 |
      fw_output->TNC_LME_H_RNG3 << 8 |
      fw_output->TNC_LME_H_RNG2 << 16 |
      fw_output->TNC_LME_H_RNG1 << 24;
  TNC_INTERP_LOG_IF(bLogEnable, "[%s] TNC_LME_H_RNG:%x [%d %d %d %d]\n",
                    __FUNCTION__, pTNC_Reg->TNC_LME_H_RNG.val,
                    pTNC_Reg->TNC_LME_H_RNG.bits.TNC_LME_H_RNG1,
                    pTNC_Reg->TNC_LME_H_RNG.bits.TNC_LME_H_RNG2,
                    pTNC_Reg->TNC_LME_H_RNG.bits.TNC_LME_H_RNG3,
                    pTNC_Reg->TNC_LME_H_RNG.bits.TNC_LME_H_RNG4);

  pTNC_Reg->TNC_LME_V_CPX.val =
      fw_output->TNC_LME_V_CPX3 |
      fw_output->TNC_LME_V_CPX2 << 8 |
      fw_output->TNC_LME_V_CPX1 << 16;
  TNC_INTERP_LOG_IF(bLogEnable, "[%s] TNC_LME_V_CPX:%x [%d %d %d]\n",
                    __FUNCTION__, pTNC_Reg->TNC_LME_V_CPX.val,
                    pTNC_Reg->TNC_LME_V_CPX.bits.TNC_LME_V_CPX1,
                    pTNC_Reg->TNC_LME_V_CPX.bits.TNC_LME_V_CPX2,
                    pTNC_Reg->TNC_LME_V_CPX.bits.TNC_LME_V_CPX3);

  pTNC_Reg->TNC_LME_DBLD_CPY_A.val =
      fw_output->TNC_LME_DBLD_CPY1 |
      fw_output->TNC_LME_DBLD_CPY0 << 16;
  pTNC_Reg->TNC_LME_DBLD_CPY_B.val =
      fw_output->TNC_LME_DBLD_CPY3 |
      fw_output->TNC_LME_DBLD_CPY2 << 16;
  TNC_INTERP_LOG_IF(bLogEnable, "[%s] TNC_LME_DBLD_CPY_A:%x [%d %d %d %d]\n",
                    __FUNCTION__, pTNC_Reg->TNC_LME_DBLD_CPY_A.val,
                    pTNC_Reg->TNC_LME_DBLD_CPY_A.bits.TNC_LME_DBLD_CPY0,
                    pTNC_Reg->TNC_LME_DBLD_CPY_A.bits.TNC_LME_DBLD_CPY1,
                    pTNC_Reg->TNC_LME_DBLD_CPY_B.bits.TNC_LME_DBLD_CPY2,
                    pTNC_Reg->TNC_LME_DBLD_CPY_B.bits.TNC_LME_DBLD_CPY3);

  pTNC_Reg->TNC_LME_DBLD_SP_A.val =
      fw_output->TNC_LME_DBLD_SP1 |
      fw_output->TNC_LME_DBLD_SP0 << 16;
  pTNC_Reg->TNC_LME_DBLD_SP_B.val =
      fw_output->TNC_LME_DBLD_SP3 |
      fw_output->TNC_LME_DBLD_SP2 << 16;
  TNC_INTERP_LOG_IF(bLogEnable, "[%s] TNC_LME_DBLD_SP:%x [%d %d %d %d]\n",
                    __FUNCTION__, pTNC_Reg->TNC_LME_DBLD_SP_A.val,
                    pTNC_Reg->TNC_LME_DBLD_SP_A.bits.TNC_LME_DBLD_SP0,
                    pTNC_Reg->TNC_LME_DBLD_SP_A.bits.TNC_LME_DBLD_SP1,
                    pTNC_Reg->TNC_LME_DBLD_SP_B.bits.TNC_LME_DBLD_SP2,
                    pTNC_Reg->TNC_LME_DBLD_SP_B.bits.TNC_LME_DBLD_SP3);

  pTNC_Reg->TNC_LME_PARA.val =
      fw_output->TNC_LME_VERT_SIGMA |
      fw_output->TNC_LME_RNG_BLD_TRANS_BIT << 16 |
      fw_output->TNC_LME_RNG_BLD_TH << 20;
  TNC_INTERP_LOG_IF(bLogEnable, "[%s] TNC_LME_PARA:%x [%d %d %d]\n",
                    __FUNCTION__, pTNC_Reg->TNC_LME_PARA.val,
                    pTNC_Reg->TNC_LME_PARA.bits.TNC_LME_RNG_BLD_TH,
                    pTNC_Reg->TNC_LME_PARA.bits.TNC_LME_RNG_BLD_TRANS_BIT,
                    pTNC_Reg->TNC_LME_PARA.bits.TNC_LME_VERT_SIGMA);

  // GTM
  pTNC_Reg->TNC_GTM_FORMAT.val =
      fw_output->TNC_GTM_CURVE_DOMAIN;
  TNC_INTERP_LOG_IF(bLogEnable, "[%s] TNC_GTM_FORMAT:%x [%d]\n", __FUNCTION__,
                    pTNC_Reg->TNC_GTM_FORMAT.val,
                    pTNC_Reg->TNC_GTM_FORMAT.bits.TNC_GTM_CURVE_DOMAIN);

  pTNC_Reg->TNC_GTM_LFTC_Y00.val =
      fw_output->TNC_GTM_LFTC_Y[1] |
      fw_output->TNC_GTM_LFTC_Y[0] << 16;
  TNC_INTERP_LOG_IF(bLogEnable, "[%s] TNC_GTM_LFTC_Y00:%x [%d %d]\n",
                    __FUNCTION__, pTNC_Reg->TNC_GTM_LFTC_Y00.val,
                    pTNC_Reg->TNC_GTM_LFTC_Y00.bits.TNC_GTM_LFTC_Y00,
                    pTNC_Reg->TNC_GTM_LFTC_Y00.bits.TNC_GTM_LFTC_Y01);

  pTNC_Reg->TNC_GTM_LFTC_Y02.val =
      fw_output->TNC_GTM_LFTC_Y[3] |
      fw_output->TNC_GTM_LFTC_Y[2] << 16;
  TNC_INTERP_LOG_IF(bLogEnable, "[%s] TNC_GTM_LFTC_Y02:%x [%d %d]\n",
                    __FUNCTION__, pTNC_Reg->TNC_GTM_LFTC_Y02.val,
                    pTNC_Reg->TNC_GTM_LFTC_Y02.bits.TNC_GTM_LFTC_Y02,
                    pTNC_Reg->TNC_GTM_LFTC_Y02.bits.TNC_GTM_LFTC_Y03);

  pTNC_Reg->TNC_GTM_LFTC_Y04.val =
      fw_output->TNC_GTM_LFTC_Y[5] |
      fw_output->TNC_GTM_LFTC_Y[4] << 16;
  TNC_INTERP_LOG_IF(bLogEnable, "[%s] TNC_GTM_LFTC_Y04:%x [%d %d]\n",
                    __FUNCTION__, pTNC_Reg->TNC_GTM_LFTC_Y04.val,
                    pTNC_Reg->TNC_GTM_LFTC_Y04.bits.TNC_GTM_LFTC_Y04,
                    pTNC_Reg->TNC_GTM_LFTC_Y04.bits.TNC_GTM_LFTC_Y05);

  pTNC_Reg->TNC_GTM_LFTC_Y06.val =
      fw_output->TNC_GTM_LFTC_Y[7] |
      fw_output->TNC_GTM_LFTC_Y[6] << 16;
  TNC_INTERP_LOG_IF(bLogEnable, "[%s] TNC_GTM_LFTC_Y06:%x [%d %d]\n",
                    __FUNCTION__, pTNC_Reg->TNC_GTM_LFTC_Y06.val,
                    pTNC_Reg->TNC_GTM_LFTC_Y06.bits.TNC_GTM_LFTC_Y06,
                    pTNC_Reg->TNC_GTM_LFTC_Y06.bits.TNC_GTM_LFTC_Y07);

  pTNC_Reg->TNC_GTM_LFTC_Y08.val =
      fw_output->TNC_GTM_LFTC_Y[9] |
      fw_output->TNC_GTM_LFTC_Y[8] << 16;
  TNC_INTERP_LOG_IF(bLogEnable, "[%s] TNC_GTM_LFTC_Y08:%x [%d %d]\n",
                    __FUNCTION__, pTNC_Reg->TNC_GTM_LFTC_Y08.val,
                    pTNC_Reg->TNC_GTM_LFTC_Y08.bits.TNC_GTM_LFTC_Y08,
                    pTNC_Reg->TNC_GTM_LFTC_Y08.bits.TNC_GTM_LFTC_Y09);

  pTNC_Reg->TNC_GTM_LFTC_Y10.val =
      fw_output->TNC_GTM_LFTC_Y[11] |
      fw_output->TNC_GTM_LFTC_Y[10] << 16;
  TNC_INTERP_LOG_IF(bLogEnable, "[%s] TNC_GTM_LFTC_Y10:%x [%d %d]\n",
                    __FUNCTION__, pTNC_Reg->TNC_GTM_LFTC_Y10.val,
                    pTNC_Reg->TNC_GTM_LFTC_Y10.bits.TNC_GTM_LFTC_Y10,
                    pTNC_Reg->TNC_GTM_LFTC_Y10.bits.TNC_GTM_LFTC_Y11);

  pTNC_Reg->TNC_GTM_LFTC_Y12.val =
      fw_output->TNC_GTM_LFTC_Y[13] |
      fw_output->TNC_GTM_LFTC_Y[12] << 16;
  TNC_INTERP_LOG_IF(bLogEnable, "[%s] TNC_GTM_LFTC_Y12:%x [%d %d]\n",
                    __FUNCTION__, pTNC_Reg->TNC_GTM_LFTC_Y12.val,
                    pTNC_Reg->TNC_GTM_LFTC_Y12.bits.TNC_GTM_LFTC_Y12,
                    pTNC_Reg->TNC_GTM_LFTC_Y12.bits.TNC_GTM_LFTC_Y13);

  pTNC_Reg->TNC_GTM_LFTC_Y14.val =
      fw_output->TNC_GTM_LFTC_Y[15] |
      fw_output->TNC_GTM_LFTC_Y[14] << 16;
  TNC_INTERP_LOG_IF(bLogEnable, "[%s] TNC_GTM_LFTC_Y14:%x [%d %d]\n",
                    __FUNCTION__, pTNC_Reg->TNC_GTM_LFTC_Y14.val,
                    pTNC_Reg->TNC_GTM_LFTC_Y14.bits.TNC_GTM_LFTC_Y14,
                    pTNC_Reg->TNC_GTM_LFTC_Y14.bits.TNC_GTM_LFTC_Y15);

  pTNC_Reg->TNC_GTM_LFTC_Y16.val =
      fw_output->TNC_GTM_LFTC_Y[16] << 16;
  TNC_INTERP_LOG_IF(bLogEnable, "[%s] TNC_GTM_LFTC_Y16:%x [%d]\n", __FUNCTION__,
                    pTNC_Reg->TNC_GTM_LFTC_Y16.val,
                    pTNC_Reg->TNC_GTM_LFTC_Y16.bits.TNC_GTM_LFTC_Y16);

  // HFE
  pTNC_Reg->TNC_HFE_V_RNG_A.val =
      fw_output->TNC_HFE_V_RNG2 |
      fw_output->TNC_HFE_V_RNG1 << 16;
  TNC_INTERP_LOG_IF(bLogEnable, "[%s] TNC_HFE_V_RNG_A:%x [%d %d]\n",
                    __FUNCTION__, pTNC_Reg->TNC_HFE_V_RNG_A.val,
                    pTNC_Reg->TNC_HFE_V_RNG_A.bits.TNC_HFE_V_RNG1,
                    pTNC_Reg->TNC_HFE_V_RNG_A.bits.TNC_HFE_V_RNG2);

  pTNC_Reg->TNC_HFE_V_RNG_B.val =
      fw_output->TNC_HFE_V_RNG4 |
      fw_output->TNC_HFE_V_RNG3 << 16;
  TNC_INTERP_LOG_IF(bLogEnable, "[%s] TNC_HFE_V_RNG_B:%x [%d %d]\n",
                    __FUNCTION__, pTNC_Reg->TNC_HFE_V_RNG_B.val,
                    pTNC_Reg->TNC_HFE_V_RNG_B.bits.TNC_HFE_V_RNG3,
                    pTNC_Reg->TNC_HFE_V_RNG_B.bits.TNC_HFE_V_RNG4);

  pTNC_Reg->TNC_HFE_H_RNG_A.val =
      fw_output->TNC_HFE_H_RNG2 |
      fw_output->TNC_HFE_H_RNG1 << 16;
  TNC_INTERP_LOG_IF(bLogEnable, "[%s] TNC_HFE_H_RNG_A:%x [%d %d]\n",
                    __FUNCTION__, pTNC_Reg->TNC_HFE_H_RNG_A.val,
                    pTNC_Reg->TNC_HFE_H_RNG_A.bits.TNC_HFE_H_RNG1,
                    pTNC_Reg->TNC_HFE_H_RNG_A.bits.TNC_HFE_H_RNG2);

  pTNC_Reg->TNC_HFE_H_RNG_B.val =
      fw_output->TNC_HFE_H_RNG4 |
      fw_output->TNC_HFE_H_RNG3 << 16;
  TNC_INTERP_LOG_IF(bLogEnable, "[%s] TNC_HFE_H_RNG_B:%x [%d %d]\n",
                    __FUNCTION__, pTNC_Reg->TNC_HFE_H_RNG_B.val,
                    pTNC_Reg->TNC_HFE_H_RNG_B.bits.TNC_HFE_H_RNG3,
                    pTNC_Reg->TNC_HFE_H_RNG_B.bits.TNC_HFE_H_RNG4);

  pTNC_Reg->TNC_HFE_Y_CPX.val =
      fw_output->TNC_HFE_Y_CPX3 |
      fw_output->TNC_HFE_Y_CPX2 << 8 |
      fw_output->TNC_HFE_Y_CPX1 << 16;
  TNC_INTERP_LOG_IF(bLogEnable, "[%s] TNC_HFE_Y_CPX:%x [%d %d %d]\n",
                    __FUNCTION__, pTNC_Reg->TNC_HFE_Y_CPX.val,
                    pTNC_Reg->TNC_HFE_Y_CPX.bits.TNC_HFE_Y_CPX1,
                    pTNC_Reg->TNC_HFE_Y_CPX.bits.TNC_HFE_Y_CPX2,
                    pTNC_Reg->TNC_HFE_Y_CPX.bits.TNC_HFE_Y_CPX3);

  pTNC_Reg->TNC_HFE_Y_CPY.val =
      fw_output->TNC_HFE_Y_CPY3 |
      fw_output->TNC_HFE_Y_CPY2 << 8 |
      fw_output->TNC_HFE_Y_CPY1 << 16 |
      fw_output->TNC_HFE_Y_CPY0 << 24;
  TNC_INTERP_LOG_IF(bLogEnable, "[%s] TNC_HFE_Y_CPY:%x [%d %d %d %d]\n",
                    __FUNCTION__, pTNC_Reg->TNC_HFE_Y_CPY.val,
                    pTNC_Reg->TNC_HFE_Y_CPY.bits.TNC_HFE_Y_CPY0,
                    pTNC_Reg->TNC_HFE_Y_CPY.bits.TNC_HFE_Y_CPY1,
                    pTNC_Reg->TNC_HFE_Y_CPY.bits.TNC_HFE_Y_CPY2,
                    pTNC_Reg->TNC_HFE_Y_CPY.bits.TNC_HFE_Y_CPY3);

  pTNC_Reg->TNC_HFE_Y_SP.val =
      fw_output->TNC_HFE_Y_SP3 |
      fw_output->TNC_HFE_Y_SP2 << 8 |
      fw_output->TNC_HFE_Y_SP1 << 16 |
      fw_output->TNC_HFE_Y_SP0 << 24;
  TNC_INTERP_LOG_IF(bLogEnable, "[%s] TNC_HFE_Y_SP:%x [%d %d %d %d]\n",
                    __FUNCTION__, pTNC_Reg->TNC_HFE_Y_SP.val,
                    pTNC_Reg->TNC_HFE_Y_SP.bits.TNC_HFE_Y_SP0,
                    pTNC_Reg->TNC_HFE_Y_SP.bits.TNC_HFE_Y_SP1,
                    pTNC_Reg->TNC_HFE_Y_SP.bits.TNC_HFE_Y_SP2,
                    pTNC_Reg->TNC_HFE_Y_SP.bits.TNC_HFE_Y_SP3);

  pTNC_Reg->TNC_HFE_BLD_CPY.val =
      fw_output->TNC_HFE_BLD_CPY3 |
      fw_output->TNC_HFE_BLD_CPY2 << 8 |
      fw_output->TNC_HFE_BLD_CPY1 << 16 |
      fw_output->TNC_HFE_BLD_CPY0 << 24;
  TNC_INTERP_LOG_IF(bLogEnable, "[%s] TNC_HFE_BLD_CPY:%x [%d %d %d %d]\n",
                    __FUNCTION__, pTNC_Reg->TNC_HFE_BLD_CPY.val,
                    pTNC_Reg->TNC_HFE_BLD_CPY.bits.TNC_HFE_BLD_CPY0,
                    pTNC_Reg->TNC_HFE_BLD_CPY.bits.TNC_HFE_BLD_CPY1,
                    pTNC_Reg->TNC_HFE_BLD_CPY.bits.TNC_HFE_BLD_CPY2,
                    pTNC_Reg->TNC_HFE_BLD_CPY.bits.TNC_HFE_BLD_CPY3);

  pTNC_Reg->TNC_HFE_BLD_SP.val =
      fw_output->TNC_HFE_BLD_SP3 |
      fw_output->TNC_HFE_BLD_SP2 << 8 |
      fw_output->TNC_HFE_BLD_SP1 << 16 |
      fw_output->TNC_HFE_BLD_SP0 << 24;
  TNC_INTERP_LOG_IF(bLogEnable, "[%s] TNC_HFE_BLD_SP:%x [%d %d %d %d]\n",
                    __FUNCTION__, pTNC_Reg->TNC_HFE_BLD_SP.val,
                    pTNC_Reg->TNC_HFE_BLD_SP.bits.TNC_HFE_BLD_SP0,
                    pTNC_Reg->TNC_HFE_BLD_SP.bits.TNC_HFE_BLD_SP1,
                    pTNC_Reg->TNC_HFE_BLD_SP.bits.TNC_HFE_BLD_SP2,
                    pTNC_Reg->TNC_HFE_BLD_SP.bits.TNC_HFE_BLD_SP3);

  pTNC_Reg->TNC_HFE_PARA.val =
      fw_output->TNC_HFE_VERT_SIGMA << 8;
  TNC_INTERP_LOG_IF(bLogEnable, "[%s] TNC_HFE_PARA:%x [%d]\n", __FUNCTION__,
                    pTNC_Reg->TNC_HFE_PARA.val,
                    pTNC_Reg->TNC_HFE_PARA.bits.TNC_HFE_VERT_SIGMA);

  // BCE
  pTNC_Reg->TNC_BCE_FORMAT.val =
      fw_output->TNC_BCE_CURVE_DOMAIN << 8;
  TNC_INTERP_LOG_IF(
      bLogEnable, "[%s] bce_format:%x [%d]\n", __FUNCTION__,
      pTNC_Reg->TNC_BCE_FORMAT.val,
      pTNC_Reg->TNC_BCE_FORMAT.bits.TNC_BCE_CURVE_DOMAIN);

  // bce curve 8 bit to 10 bit
  for (int i = 0; i < BCE_LUT_SIZE; i++) {
    pTNC_Reg->TNC_BCE_CURVE_LUT[i].val =
    (fw_output->TNC_BCE_TONECURVE[i * 3]) |
    (fw_output->TNC_BCE_TONECURVE[i * 3 + 1] << 10) |
    (fw_output->TNC_BCE_TONECURVE[i * 3 + 2] << 20);

    TNC_INTERP_LOG_IF(bLogEnable, "[%s] bce_curve_lut[%d]:%x [%d %d %d]\n",
                      __FUNCTION__, i, pTNC_Reg->TNC_BCE_CURVE_LUT[i].val,
                      pTNC_Reg->TNC_BCE_CURVE_LUT[i].bits.TNC_BCE_TONECURVE_0,
                      pTNC_Reg->TNC_BCE_CURVE_LUT[i].bits.TNC_BCE_TONECURVE_1,
                      pTNC_Reg->TNC_BCE_CURVE_LUT[i].bits.TNC_BCE_TONECURVE_2);
  }

  pTNC_Reg->TNC_BCE_BLK_NUM.val =
      fw_output->bces_blk_x_num |
      fw_output->bces_blk_y_num << 16;

  // HFR
  pTNC_Reg->TNC_HFR_PARA.val =
      fw_output->TNC_HFR_B_NEG |
      fw_output->TNC_HFR_B_POS << 8 |
      fw_output->TNC_HFR_A_NEG << 16 |
      fw_output->TNC_HFR_A_POS << 24;
  TNC_INTERP_LOG_IF(bLogEnable, "[%s] TNC_HFR_PARA:%x [%d %d %d %d]\n",
                    __FUNCTION__, pTNC_Reg->TNC_HFR_PARA.val,
                    pTNC_Reg->TNC_HFR_PARA.bits.TNC_HFR_A_POS,
                    pTNC_Reg->TNC_HFR_PARA.bits.TNC_HFR_A_NEG,
                    pTNC_Reg->TNC_HFR_PARA.bits.TNC_HFR_B_POS,
                    pTNC_Reg->TNC_HFR_PARA.bits.TNC_HFR_B_NEG);

  pTNC_Reg->TNC_HFR_SAT_CTL.val =
      fw_output->TNC_HFR_SAT_EN;
  TNC_INTERP_LOG_IF(bLogEnable, "[%s][SAT] module_en:%x [%d]", __FUNCTION__,
                    pTNC_Reg->TNC_HFR_SAT_CTL.val,
                    pTNC_Reg->TNC_HFR_SAT_CTL.bits.TNC_HFR_SAT_EN);

  pTNC_Reg->TNC_HFR_SAT_GAIN_R.val =
      fw_output->TNC_HFR_SAT_GAIN_N_SLP_R |
      fw_output->TNC_HFR_SAT_GAIN_P_SLP_R << 16;
  TNC_INTERP_LOG_IF(bLogEnable, "[%s] TNC_HFR_SAT_GAIN_R:%x [%d %d]",
                    __FUNCTION__, pTNC_Reg->TNC_HFR_SAT_GAIN_R.val,
                    pTNC_Reg->TNC_HFR_SAT_GAIN_R.bits.TNC_HFR_SAT_GAIN_N_SLP_R,
                    pTNC_Reg->TNC_HFR_SAT_GAIN_R.bits.TNC_HFR_SAT_GAIN_P_SLP_R);

  pTNC_Reg->TNC_HFR_SAT_GAIN_G.val =
      fw_output->TNC_HFR_SAT_GAIN_N_SLP_G |
      fw_output->TNC_HFR_SAT_GAIN_P_SLP_G << 16;
  TNC_INTERP_LOG_IF(bLogEnable, "[%s] TNC_HFR_SAT_GAIN_G:%x [%d %d]",
                    __FUNCTION__, pTNC_Reg->TNC_HFR_SAT_GAIN_G.val,
                    pTNC_Reg->TNC_HFR_SAT_GAIN_G.bits.TNC_HFR_SAT_GAIN_N_SLP_G,
                    pTNC_Reg->TNC_HFR_SAT_GAIN_G.bits.TNC_HFR_SAT_GAIN_P_SLP_G);

  pTNC_Reg->TNC_HFR_SAT_GAIN_B.val =
      fw_output->TNC_HFR_SAT_GAIN_N_SLP_B |
      fw_output->TNC_HFR_SAT_GAIN_P_SLP_B << 16;
  TNC_INTERP_LOG_IF(bLogEnable, "[%s] TNC_HFR_SAT_GAIN_B:%x [%d %d]",
                    __FUNCTION__, pTNC_Reg->TNC_HFR_SAT_GAIN_B.val,
                    pTNC_Reg->TNC_HFR_SAT_GAIN_B.bits.TNC_HFR_SAT_GAIN_N_SLP_B,
                    pTNC_Reg->TNC_HFR_SAT_GAIN_B.bits.TNC_HFR_SAT_GAIN_P_SLP_B);

  pTNC_Reg->TNC_HFR_SAT_GAIN_LO_RG.val =
      fw_output->TNC_HFR_SAT_GAIN_LO_G |
      fw_output->TNC_HFR_SAT_GAIN_LO_R << 16;
  TNC_INTERP_LOG_IF(
      bLogEnable, "[%s] TNC_HFR_SAT_GAIN_LO_RG:%x [%d %d]", __FUNCTION__,
      pTNC_Reg->TNC_HFR_SAT_GAIN_LO_RG.val,
      pTNC_Reg->TNC_HFR_SAT_GAIN_LO_RG.bits.TNC_HFR_SAT_GAIN_LO_G,
      pTNC_Reg->TNC_HFR_SAT_GAIN_LO_RG.bits.TNC_HFR_SAT_GAIN_LO_R);

  pTNC_Reg->TNC_HFR_SAT_GAIN_LO_B.val =
      fw_output->TNC_HFR_SAT_GAIN_LO_B << 16;
  TNC_INTERP_LOG_IF(
      bLogEnable, "[%s][SAT] TNC_HFR_SAT_GAIN_LO_B:%x [%d]",
      __FUNCTION__, pTNC_Reg->TNC_HFR_SAT_GAIN_LO_B.val,
      pTNC_Reg->TNC_HFR_SAT_GAIN_LO_B.bits.TNC_HFR_SAT_GAIN_LO_B);

  // NEW ADD
  pTNC_Reg->TNC_LME_RNG_P_CPX.val =
      fw_output->TNC_LME_RNG_P_CPX4 |
      fw_output->TNC_LME_RNG_P_CPX3 << 8 |
      fw_output->TNC_LME_RNG_P_CPX2 << 16 |
      fw_output->TNC_LME_RNG_P_CPX1 << 24;
  TNC_INTERP_LOG_IF(bLogEnable, "[%s] TNC_LME_RNG_P_CPX:%x [%d %d %d %d]\n",
      __FUNCTION__, pTNC_Reg->TNC_LME_RNG_P_CPX.val,
      pTNC_Reg->TNC_LME_RNG_P_CPX.bits.TNC_LME_RNG_P_CPX1,
      pTNC_Reg->TNC_LME_RNG_P_CPX.bits.TNC_LME_RNG_P_CPX2,
      pTNC_Reg->TNC_LME_RNG_P_CPX.bits.TNC_LME_RNG_P_CPX3,
      pTNC_Reg->TNC_LME_RNG_P_CPX.bits.TNC_LME_RNG_P_CPX4);

  pTNC_Reg->TNC_LME_V_RNG_P_A.val =
      fw_output->TNC_LME_V_RNG_P_CPY3 |
      fw_output->TNC_LME_V_RNG_P_CPY2 << 8 |
      fw_output->TNC_LME_V_RNG_P_CPY1 << 16 |
      fw_output->TNC_LME_V_RNG_P_CPY0 << 24;
  TNC_INTERP_LOG_IF(bLogEnable, "[%s] TNC_LME_V_RNG_P_A:%x [%d %d %d %d]\n",
      __FUNCTION__, pTNC_Reg->TNC_LME_V_RNG_P_A.val,
      pTNC_Reg->TNC_LME_V_RNG_P_A.bits.TNC_LME_V_RNG_P_CPY0,
      pTNC_Reg->TNC_LME_V_RNG_P_A.bits.TNC_LME_V_RNG_P_CPY1,
      pTNC_Reg->TNC_LME_V_RNG_P_A.bits.TNC_LME_V_RNG_P_CPY2,
      pTNC_Reg->TNC_LME_V_RNG_P_A.bits.TNC_LME_V_RNG_P_CPY3);

  pTNC_Reg->TNC_LME_V_RNG_P_B.val =
      fw_output->TNC_LME_V_RNG_P_SP1 |
      fw_output->TNC_LME_V_RNG_P_SP0 << 10 |
      fw_output->TNC_LME_V_RNG_P_CPY4 << 24;
  TNC_INTERP_LOG_IF(bLogEnable, "[%s] TNC_LME_V_RNG_P_B:%x [%d %d %d]\n",
      __FUNCTION__, pTNC_Reg->TNC_LME_V_RNG_P_B.val,
      pTNC_Reg->TNC_LME_V_RNG_P_B.bits.TNC_LME_V_RNG_P_CPY4,
      pTNC_Reg->TNC_LME_V_RNG_P_B.bits.TNC_LME_V_RNG_P_SP0,
      pTNC_Reg->TNC_LME_V_RNG_P_B.bits.TNC_LME_V_RNG_P_SP1);

  pTNC_Reg->TNC_LME_V_RNG_P_C.val =
      fw_output->TNC_LME_V_RNG_P_SP4 |
      fw_output->TNC_LME_V_RNG_P_SP3 << 10 |
      fw_output->TNC_LME_V_RNG_P_SP2 << 20;
  TNC_INTERP_LOG_IF(bLogEnable, "[%s] TNC_LME_V_RNG_P_C:%x [%d %d %d]\n",
      __FUNCTION__, pTNC_Reg->TNC_LME_V_RNG_P_C.val,
      pTNC_Reg->TNC_LME_V_RNG_P_C.bits.TNC_LME_V_RNG_P_SP2,
      pTNC_Reg->TNC_LME_V_RNG_P_C.bits.TNC_LME_V_RNG_P_SP3,
      pTNC_Reg->TNC_LME_V_RNG_P_C.bits.TNC_LME_V_RNG_P_SP4);

  pTNC_Reg->TNC_LME_H_RNG_P_A.val =
      fw_output->TNC_LME_H_RNG_P_CPY3 |
      fw_output->TNC_LME_H_RNG_P_CPY2 << 8 |
      fw_output->TNC_LME_H_RNG_P_CPY1 << 16 |
      fw_output->TNC_LME_H_RNG_P_CPY0 << 24;
  TNC_INTERP_LOG_IF(bLogEnable, "[%s] TNC_LME_H_RNG_P_A:%x [%d %d %d %d]\n",
      __FUNCTION__, pTNC_Reg->TNC_LME_H_RNG_P_A.val,
      pTNC_Reg->TNC_LME_H_RNG_P_A.bits.TNC_LME_H_RNG_P_CPY0,
      pTNC_Reg->TNC_LME_H_RNG_P_A.bits.TNC_LME_H_RNG_P_CPY1,
      pTNC_Reg->TNC_LME_H_RNG_P_A.bits.TNC_LME_H_RNG_P_CPY2,
      pTNC_Reg->TNC_LME_H_RNG_P_A.bits.TNC_LME_H_RNG_P_CPY3);

  pTNC_Reg->TNC_LME_H_RNG_P_B.val =
      fw_output->TNC_LME_H_RNG_P_SP1 |
      fw_output->TNC_LME_H_RNG_P_SP0 << 10 |
      fw_output->TNC_LME_H_RNG_P_CPY4 << 24;
  TNC_INTERP_LOG_IF(bLogEnable, "[%s] TNC_LME_H_RNG_P_B:%x [%d %d %d]\n",
      __FUNCTION__, pTNC_Reg->TNC_LME_H_RNG_P_B.val,
      pTNC_Reg->TNC_LME_H_RNG_P_B.bits.TNC_LME_H_RNG_P_CPY4,
      pTNC_Reg->TNC_LME_H_RNG_P_B.bits.TNC_LME_H_RNG_P_SP0,
      pTNC_Reg->TNC_LME_H_RNG_P_B.bits.TNC_LME_H_RNG_P_SP1);

  pTNC_Reg->TNC_LME_H_RNG_P_C.val =
      fw_output->TNC_LME_H_RNG_P_SP4 |
      fw_output->TNC_LME_H_RNG_P_SP3 << 10 |
      fw_output->TNC_LME_H_RNG_P_SP2 << 20;
  TNC_INTERP_LOG_IF(bLogEnable, "[%s] TNC_LME_H_RNG_P_C:%x [%d %d %d]\n",
      __FUNCTION__, pTNC_Reg->TNC_LME_H_RNG_P_C.val,
      pTNC_Reg->TNC_LME_H_RNG_P_C.bits.TNC_LME_H_RNG_P_SP2,
      pTNC_Reg->TNC_LME_H_RNG_P_C.bits.TNC_LME_H_RNG_P_SP3,
      pTNC_Reg->TNC_LME_H_RNG_P_C.bits.TNC_LME_H_RNG_P_SP4);

  pTNC_Reg->TNC_LME_RNG_N_CPX.val =
      fw_output->TNC_LME_RNG_N_CPX4 |
      fw_output->TNC_LME_RNG_N_CPX3 << 8 |
      fw_output->TNC_LME_RNG_N_CPX2 << 16 |
      fw_output->TNC_LME_RNG_N_CPX1 << 24;
  TNC_INTERP_LOG_IF(bLogEnable, "[%s] TNC_LME_RNG_N_CPX:%x [%d %d %d %d]\n",
      __FUNCTION__, pTNC_Reg->TNC_LME_RNG_N_CPX.val,
      pTNC_Reg->TNC_LME_RNG_N_CPX.bits.TNC_LME_RNG_N_CPX1,
      pTNC_Reg->TNC_LME_RNG_N_CPX.bits.TNC_LME_RNG_N_CPX2,
      pTNC_Reg->TNC_LME_RNG_N_CPX.bits.TNC_LME_RNG_N_CPX3,
      pTNC_Reg->TNC_LME_RNG_N_CPX.bits.TNC_LME_RNG_N_CPX4);

  pTNC_Reg->TNC_LME_V_RNG_N_A.val =
      fw_output->TNC_LME_V_RNG_N_CPY3 |
      fw_output->TNC_LME_V_RNG_N_CPY2 << 8 |
      fw_output->TNC_LME_V_RNG_N_CPY1 << 16 |
      fw_output->TNC_LME_V_RNG_N_CPY0 << 24;
  TNC_INTERP_LOG_IF(bLogEnable, "[%s] TNC_LME_V_RNG_N_A:%x [%d %d %d %d]\n",
      __FUNCTION__, pTNC_Reg->TNC_LME_V_RNG_N_A.val,
      pTNC_Reg->TNC_LME_V_RNG_N_A.bits.TNC_LME_V_RNG_N_CPY0,
      pTNC_Reg->TNC_LME_V_RNG_N_A.bits.TNC_LME_V_RNG_N_CPY1,
      pTNC_Reg->TNC_LME_V_RNG_N_A.bits.TNC_LME_V_RNG_N_CPY2,
      pTNC_Reg->TNC_LME_V_RNG_N_A.bits.TNC_LME_V_RNG_N_CPY3);

  pTNC_Reg->TNC_LME_V_RNG_N_B.val =
      fw_output->TNC_LME_V_RNG_N_SP1 |
      fw_output->TNC_LME_V_RNG_N_SP0 << 10 |
      fw_output->TNC_LME_V_RNG_N_CPY4 << 24;
  TNC_INTERP_LOG_IF(bLogEnable, "[%s] TNC_LME_V_RNG_N_B:%x [%d %d %d]\n",
      __FUNCTION__, pTNC_Reg->TNC_LME_V_RNG_N_B.val,
      pTNC_Reg->TNC_LME_V_RNG_N_B.bits.TNC_LME_V_RNG_N_CPY4,
      pTNC_Reg->TNC_LME_V_RNG_N_B.bits.TNC_LME_V_RNG_N_SP0,
      pTNC_Reg->TNC_LME_V_RNG_N_B.bits.TNC_LME_V_RNG_N_SP1);

  pTNC_Reg->TNC_LME_V_RNG_N_C.val =
      fw_output->TNC_LME_V_RNG_N_SP4 |
      fw_output->TNC_LME_V_RNG_N_SP3 << 10 |
      fw_output->TNC_LME_V_RNG_N_SP2 << 20;
  TNC_INTERP_LOG_IF(bLogEnable, "[%s] TNC_LME_V_RNG_N_C:%x [%d %d %d]\n",
      __FUNCTION__, pTNC_Reg->TNC_LME_V_RNG_N_C.val,
      pTNC_Reg->TNC_LME_V_RNG_N_C.bits.TNC_LME_V_RNG_N_SP2,
      pTNC_Reg->TNC_LME_V_RNG_N_C.bits.TNC_LME_V_RNG_N_SP3,
      pTNC_Reg->TNC_LME_V_RNG_N_C.bits.TNC_LME_V_RNG_N_SP4);

  pTNC_Reg->TNC_LME_H_RNG_N_A.val =
      fw_output->TNC_LME_H_RNG_N_CPY3 |
      fw_output->TNC_LME_H_RNG_N_CPY2 << 8 |
      fw_output->TNC_LME_H_RNG_N_CPY1 << 16 |
      fw_output->TNC_LME_H_RNG_N_CPY0 << 24;
  TNC_INTERP_LOG_IF(bLogEnable, "[%s] TNC_LME_H_RNG_N_A:%x [%d %d %d %d]\n",
      __FUNCTION__, pTNC_Reg->TNC_LME_H_RNG_N_A.val,
      pTNC_Reg->TNC_LME_H_RNG_N_A.bits.TNC_LME_H_RNG_N_CPY0,
      pTNC_Reg->TNC_LME_H_RNG_N_A.bits.TNC_LME_H_RNG_N_CPY1,
      pTNC_Reg->TNC_LME_H_RNG_N_A.bits.TNC_LME_H_RNG_N_CPY2,
      pTNC_Reg->TNC_LME_H_RNG_N_A.bits.TNC_LME_H_RNG_N_CPY3);

  pTNC_Reg->TNC_LME_H_RNG_N_B.val =
      fw_output->TNC_LME_H_RNG_N_SP1 |
      fw_output->TNC_LME_H_RNG_N_SP0 << 10 |
      fw_output->TNC_LME_H_RNG_N_CPY4 << 24;
  TNC_INTERP_LOG_IF(bLogEnable, "[%s] TNC_LME_H_RNG_N_B:%x [%d %d %d]\n",
      __FUNCTION__, pTNC_Reg->TNC_LME_H_RNG_N_B.val,
      pTNC_Reg->TNC_LME_H_RNG_N_B.bits.TNC_LME_H_RNG_N_CPY4,
      pTNC_Reg->TNC_LME_H_RNG_N_B.bits.TNC_LME_H_RNG_N_SP0,
      pTNC_Reg->TNC_LME_H_RNG_N_B.bits.TNC_LME_H_RNG_N_SP1);

  pTNC_Reg->TNC_LME_H_RNG_N_C.val =
      fw_output->TNC_LME_H_RNG_N_SP4 |
      fw_output->TNC_LME_H_RNG_N_SP3 << 10 |
      fw_output->TNC_LME_H_RNG_N_SP2 << 20;
  TNC_INTERP_LOG_IF(bLogEnable, "[%s] TNC_LME_H_RNG_N_C:%x [%d %d %d]\n",
      __FUNCTION__, pTNC_Reg->TNC_LME_H_RNG_N_C.val,
      pTNC_Reg->TNC_LME_H_RNG_N_C.bits.TNC_LME_H_RNG_N_SP2,
      pTNC_Reg->TNC_LME_H_RNG_N_C.bits.TNC_LME_H_RNG_N_SP3,
      pTNC_Reg->TNC_LME_H_RNG_N_C.bits.TNC_LME_H_RNG_N_SP4);
}

}  // namespace v1_0
}  // namespace isphal
}  // namespace mtk
