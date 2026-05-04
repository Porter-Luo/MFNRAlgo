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

#define LOG_TAG "FW_ME"

// isp7_fw_me_dll.cpp : Defines the exported functions for the DLL application.
#include <isp7_fw_me_dll.h>
#include <stdio.h>
#include <string.h>

#ifndef FW_ME_MAX
#define FW_ME_MAX(a, b) (((a) > (b)) ? (a) : (b))
#endif
#ifndef FW_ME_MIN
#define FW_ME_MIN(a, b) (((a) < (b)) ? (a) : (b))
#endif

#define FW_ME_CLIP(in, lw, up) ((in < lw) ? lw : ((in > up) ? up : in))

CAM_ULOG_DECLARE_MODULE_ID(MOD_HALISP_QUALITY)

typedef struct _FB_STA {
  MUINT32 Bg_Lmvar_Lfmb_Lhv_cnt;
  MUINT32 Bg_Lmvar_Lfmb_Hhv_cnt;
  MUINT32 Bg_Lmvar_Hfmb_Lhv_cnt;
  MUINT32 Bg_Lmvar_Hfmb_Hhv_cnt;
  MUINT32 Bg_Hmvar_Lfmb_Lhv_cnt;
  MUINT32 Bg_Hmvar_Lfmb_Hhv_cnt;
  MUINT32 Bg_Hmvar_Hfmb_Lhv_cnt;
  MUINT32 Bg_Hmvar_Hfmb_Hhv_cnt;

  MUINT32 Fg_Lmvar_Lfmb_Lhv_cnt;
  MUINT32 Fg_Lmvar_Lfmb_Hhv_cnt;
  MUINT32 Fg_Lmvar_Hfmb_Lhv_cnt;
  MUINT32 Fg_Lmvar_Hfmb_Hhv_cnt;
  MUINT32 Fg_Hmvar_Lfmb_Lhv_cnt;
  MUINT32 Fg_Hmvar_Lfmb_Hhv_cnt;
  MUINT32 Fg_Hmvar_Hfmb_Lhv_cnt;
  MUINT32 Fg_Hmvar_Hfmb_Hhv_cnt;
} FB_STA;

/*
typedef struct _TAG_FRM_STA_MVS_HIER
{
        unsigned int sad_sum_texture[4];
        unsigned int ac_sad_sum_texture[4];
        unsigned int zero_sad_sum_texture[4];
        unsigned int zero_ac_sad_sum_texture[4];
        unsigned int dc_diff_blk_cnt_colocate[6];
        unsigned int dc_diff_blk_cnt_best_cand[6];
        unsigned int blk_cnt_texture[4];
        unsigned int temporal_mv_diff_sum;
        unsigned int fmb_blk_cnt;
}
FRM_STA_MVS_HIER;

typedef struct _TAG_FRM_STA
{
        FRM_STA_MVS_HIER L0_S0;
        FRM_STA_MVS_HIER L0_S1;
        FRM_STA_MVS_HIER L1;
}
FRM_STA_MVS;
*/

typedef struct _FRM_STA_MVP {
    MUINT32 SadDOG;
    MUINT32 MvVar;
    MUINT32 MvEdge;
    MUINT32 FrmConf;
    MUINT32 mv_x_hist[24];
    MUINT32 mv_y_hist[16];
    MUINT32 mv_edge_x_hist[16];
    MUINT32 mv_edge_y_hist[16];
    FB_STA FallbackStatus;
} FRM_STA_MVP;

void fw_me_update_me_mode0(
    ISP_HW_ME_T* pHW_ME_REG,
    FW_ME_FST* pFWME_FST,
    const isp_fwme_Param* const pNVRAM_FW_ME,
    const isp_fwmecfgbi_Param* const pNVRAM_FW_ME_CFG_BI,
    const isp_fwmecfgbs_Param* const pNVRAM_FW_ME_CFG_BS,
    const MUINT32* const pHWME_FST_T_minus2_mode0,
    const MUINT32* const pHWME_FST_T_minus2_mode1,
    const FB_FST* const pMMG_FBFST,
    const FW_ME_FST* const pFWME_FST_T_minus1,
    const FW_ME_TCY_FST_T* const pTCY_FST,
    const WPE_FST* const pWPE_FST);

void fw_me_update_me_mode1(ISP_HW_ME_T* pHW_ME_REG,
                           const MMG_RST* const pMMG_RST,
                           const MUINT32* const pHWME_FST_T_mode0);

void update_tcy_dep_reg(ISP_HW_ME_T* pHW_ME_REG,
                        const isp_fwmecfgbs_Param* pNVRAM_FW_ME_CFG_BS,
                        int tcy_strength);

void fw_me_adb(ISP_HW_ME_T* pHW_ME_REG,
    const isp_fwmecfgbi_Param* const pNVRAM_FW_ME_CFG_BI,
    const isp_fwmecfgbs_Param* const pNVRAM_FW_ME_CFG_BS);

void fw_me_update_mock_mode(ISP_HW_ME_T* pHW_ME_REG);

#if 0
void dump_frm_sta_mvs_hier_info(const FRM_STA_MVS_HIER* pinfo) {
    CAM_ULOGMD("sad         =");
    for (int i = 0; i < 4; i++) {
        if (pinfo->blk_cnt_texture[i] == 0)
            CAM_ULOGMD(" %11d", 0);
        else
            CAM_ULOGMD(" %11d",
              (pinfo->sad_sum_texture[i] +
              (pinfo->blk_cnt_texture[i] >> 1)) /
              pinfo->blk_cnt_texture[i]);
    }
    CAM_ULOGMD("\n");

    CAM_ULOGMD("ac_sad      =");
    for (int i = 0; i < 4; i++) {
        if (pinfo->blk_cnt_texture[i] == 0)
            CAM_ULOGMD(" %11d", 0);
        else
            CAM_ULOGMD(" %11d",
              (pinfo->ac_sad_sum_texture[i] +
              (pinfo->blk_cnt_texture[i] >> 1)) /
              pinfo->blk_cnt_texture[i]);
    }
    CAM_ULOGMD("\n");

    CAM_ULOGMD("zero_sad    =");
    for (int i = 0; i < 4; i++) {
        if (pinfo->blk_cnt_texture[i] == 0)
            CAM_ULOGMD(" %11d", 0);
        else
            CAM_ULOGMD(" %11d",
              (pinfo->zero_sad_sum_texture[i] +
              (pinfo->blk_cnt_texture[i] >> 1)) /
              pinfo->blk_cnt_texture[i]);
    }
    CAM_ULOGMD("\n");

    CAM_ULOGMD("zero_ac_sad =");
    for (int i = 0; i < 4; i++) {
        if (pinfo->blk_cnt_texture[i] == 0)
            CAM_ULOGMD(" %11d", 0);
        else
            CAM_ULOGMD(" %11d",
              (pinfo->zero_ac_sad_sum_texture[i] +
              (pinfo->blk_cnt_texture[i] >> 1)) /
              pinfo->blk_cnt_texture[i]);
    }
    CAM_ULOGMD("\n");

    int sum_blk_cnt =
      pinfo->blk_cnt_texture[0] +
      pinfo->blk_cnt_texture[1] +
      pinfo->blk_cnt_texture[2] +
      pinfo->blk_cnt_texture[3];
    CAM_ULOGMD("blk_cnt ="
      "%10d%% %10d%% %10d%% %10d%%\n",
      (100 * pinfo->blk_cnt_texture[0] + sum_blk_cnt / 2) /
      sum_blk_cnt, (100 * pinfo->blk_cnt_texture[1] + sum_blk_cnt / 2) /
      sum_blk_cnt, (100 * pinfo->blk_cnt_texture[2] + sum_blk_cnt / 2) /
      sum_blk_cnt, (100 * pinfo->blk_cnt_texture[3] + sum_blk_cnt / 2) /
      sum_blk_cnt);
    CAM_ULOGMD("blk_cnt sum = %11d\n", sum_blk_cnt);

    CAM_ULOGMD("dc_diff_blk_cnt_colocate  = ");
    for (int i = 0; i < 6; i++)
        CAM_ULOGMD(" %7d%%",
          (100 * pinfo->dc_diff_blk_cnt_colocate[i] +
          sum_blk_cnt / 2) / sum_blk_cnt);
    CAM_ULOGMD("\n");

    CAM_ULOGMD("dc_diff_blk_cnt_best_cand = ");
    for (int i = 0; i < 6; i++)
        CAM_ULOGMD(" %7d%%",
          (100 * pinfo->dc_diff_blk_cnt_best_cand[i] +
          sum_blk_cnt / 2) / sum_blk_cnt);
    CAM_ULOGMD("\n");

    CAM_ULOGMD("temporal_mv_diff_sum(1/16) = %d\n",
      16 * pinfo->temporal_mv_diff_sum / sum_blk_cnt);
    CAM_ULOGMD("fmb_blk_cnt          = %d%%\n",
      (100 * pinfo->fmb_blk_cnt + sum_blk_cnt / 2) /
      sum_blk_cnt);
}
#endif

void fw_me_core(const isp_fwme_Param* const pNVRAM_FW_ME,
    const MUINT32* const pHWME_FST_T_minus2_mode0,
    const MUINT32* const pHWME_FST_T_minus2_mode1,
    const FB_FST* const pMMG_FBFST,
    const FW_ME_FST* const pFWME_FST_T_minus1,
    FW_ME_FST* pFWME_FST,
    const WPE_FST* const pWPE_FST) {
    // CAM_ULOGMD("FW_ME Fallback detection start!\n");
    float floating_prec = 100.0;
    float fDEGRADE_RATE = pNVRAM_FW_ME->DEGRADE_RATE / floating_prec;
    float fHIGH_MVVAR_THD =
        pNVRAM_FW_ME->HIGH_MVVAR_THD / floating_prec;
    float fBG_MVVAR_L_THD =
        pNVRAM_FW_ME->BG_MVVAR_L_THD / floating_prec;
    float fBG_MVVAR_M_THD =
        pNVRAM_FW_ME->BG_MVVAR_M_THD / floating_prec;
    float fBG_MVVAR_H_THD =
        pNVRAM_FW_ME->BG_MVVAR_H_THD / floating_prec;
    float fBG_MVVAR_THD_PLUS =
        pNVRAM_FW_ME->BG_MVVAR_THD_PLUS / floating_prec;
    // pNVRAM->FB_GMM_MAPPING_EN

    float THD_PLUS = fBG_MVVAR_THD_PLUS;
    MUINT32 FBD_DURATION =
        (pFWME_FST_T_minus1 != NULL) ? pFWME_FST_T_minus1->fb_duration : 0;

    if (pFWME_FST_T_minus1 != NULL && (pFWME_FST_T_minus1->fb_lvl > 0)) {
        if (FBD_DURATION > pNVRAM_FW_ME->DURATION_THD) {
            THD_PLUS -= FBD_DURATION * fDEGRADE_RATE;
            THD_PLUS = (THD_PLUS >= 0) ? THD_PLUS : 0;
        }
        fBG_MVVAR_L_THD =
        (fBG_MVVAR_L_THD + THD_PLUS) > 1 ? 1 : (fBG_MVVAR_L_THD + THD_PLUS);
        fBG_MVVAR_M_THD =
        (fBG_MVVAR_M_THD + THD_PLUS) > 1 ? 1 : (fBG_MVVAR_M_THD + THD_PLUS);
        fBG_MVVAR_H_THD =
        (fBG_MVVAR_H_THD + THD_PLUS) > 1 ? 1 : (fBG_MVVAR_H_THD + THD_PLUS);
    }

#if 0
    if (pHWME_FST_T_minus1_mode0 != NULL &&
        pHWME_FST_T_minus1_mode1 != NULL) {
        // MVS frame statistic parser
        FRM_STA_MVS frm_sta;
        memset(&frm_sta, 0, sizeof(FRM_STA_MVS));
        int l1srt = 13;
        int l0srt = 13;
        for (int i = 0; i < 4; i++) {
            frm_sta.L0_S1.sad_sum_texture[i] =
                pHWME_FST_T_minus1_mode1[l0srt + 0 + i];
            frm_sta.L0_S1.ac_sad_sum_texture[i] =
                pHWME_FST_T_minus1_mode1[l0srt + 8 + i];
            frm_sta.L0_S1.zero_sad_sum_texture[i] =
                pHWME_FST_T_minus1_mode1[l0srt + 16 + i];
            frm_sta.L0_S1.zero_ac_sad_sum_texture[i] =
                pHWME_FST_T_minus1_mode1[l0srt + 24 + i];

            frm_sta.L0_S0.sad_sum_texture[i] =
                pHWME_FST_T_minus1_mode0[l0srt + 0 + i];
            frm_sta.L0_S0.ac_sad_sum_texture[i] =
                pHWME_FST_T_minus1_mode0[l0srt + 8 + i];
            frm_sta.L0_S0.zero_sad_sum_texture[i] =
                pHWME_FST_T_minus1_mode0[l0srt + 16 + i];
            frm_sta.L0_S0.zero_ac_sad_sum_texture[i] =
                pHWME_FST_T_minus1_mode0[l0srt + 24 + i];

            frm_sta.L1.sad_sum_texture[i] =
                pHWME_FST_T_minus1_mode0[l1srt + 4 + i];
            frm_sta.L1.ac_sad_sum_texture[i] =
                pHWME_FST_T_minus1_mode0[l1srt + 12 + i];
            frm_sta.L1.zero_sad_sum_texture[i] =
                pHWME_FST_T_minus1_mode0[l1srt + 20 + i];
            frm_sta.L1.zero_ac_sad_sum_texture[i] =
                pHWME_FST_T_minus1_mode0[l1srt + 28 + i];
        }
        for (int i = 0; i < 3; i++) {
            frm_sta.L0_S1.dc_diff_blk_cnt_colocate[2 * i] =
                pHWME_FST_T_minus1_mode1[l0srt + 32 + i] & 0xFFFF;
            frm_sta.L0_S1.dc_diff_blk_cnt_colocate[2 * i + 1] =
                pHWME_FST_T_minus1_mode1[l0srt + 32 + i] >> 16;
            frm_sta.L0_S1.dc_diff_blk_cnt_best_cand[2 * i] =
                pHWME_FST_T_minus1_mode1[l0srt + 35 + i] & 0xFFFF;
            frm_sta.L0_S1.dc_diff_blk_cnt_best_cand[2 * i + 1] =
                pHWME_FST_T_minus1_mode1[l0srt + 35 + i] >> 16;

            frm_sta.L0_S0.dc_diff_blk_cnt_colocate[2 * i] =
                pHWME_FST_T_minus1_mode0[l0srt + 32 + i] & 0xFFFF;
            frm_sta.L0_S0.dc_diff_blk_cnt_colocate[2 * i + 1] =
                pHWME_FST_T_minus1_mode0[l0srt + 32 + i] >> 16;
            frm_sta.L0_S0.dc_diff_blk_cnt_best_cand[2 * i] =
                pHWME_FST_T_minus1_mode0[l0srt + 35 + i] & 0xFFFF;
            frm_sta.L0_S0.dc_diff_blk_cnt_best_cand[2 * i + 1] =
                pHWME_FST_T_minus1_mode0[l0srt + 35 + i] >> 16;

            frm_sta.L1.dc_diff_blk_cnt_colocate[2 * i] =
                pHWME_FST_T_minus1_mode0[l1srt + 38 + i] & 0xFFFF;
            frm_sta.L1.dc_diff_blk_cnt_colocate[2 * i + 1] =
                pHWME_FST_T_minus1_mode0[l1srt + 38 + i] >> 16;
            frm_sta.L1.dc_diff_blk_cnt_best_cand[2 * i] =
                pHWME_FST_T_minus1_mode0[l1srt + 41 + i] & 0xFFFF;
            frm_sta.L1.dc_diff_blk_cnt_best_cand[2 * i + 1] =
                pHWME_FST_T_minus1_mode0[l1srt + 41 + i] >> 16;
        }

        for (int i = 0; i < 2; i++) {
            frm_sta.L0_S1.blk_cnt_texture[2 * i] =
                pHWME_FST_T_minus1_mode1[l0srt + 44 + i] & 0xFFFF;
            frm_sta.L0_S1.blk_cnt_texture[2 * i + 1] =
                pHWME_FST_T_minus1_mode1[l0srt + 44 + i] >> 16;

            frm_sta.L0_S0.blk_cnt_texture[2 * i] =
                pHWME_FST_T_minus1_mode0[l0srt + 44 + i] & 0xFFFF;
            frm_sta.L0_S0.blk_cnt_texture[2 * i + 1] =
                pHWME_FST_T_minus1_mode0[l0srt + 44 + i] >> 16;

            frm_sta.L1.blk_cnt_texture[2 * i] =
                pHWME_FST_T_minus1_mode0[l1srt + 46 + i] & 0xFFFF;
            frm_sta.L1.blk_cnt_texture[2 * i + 1] =
                pHWME_FST_T_minus1_mode0[l1srt + 46 + i] >> 16;
        }
        frm_sta.L0_S1.temporal_mv_diff_sum =
            pHWME_FST_T_minus1_mode1[l0srt + 48];
        frm_sta.L0_S1.fmb_blk_cnt =
            pHWME_FST_T_minus1_mode1[l0srt + 50] & 0xFFFF;

        frm_sta.L0_S0.temporal_mv_diff_sum =
            pHWME_FST_T_minus1_mode0[l0srt + 48];
        frm_sta.L0_S0.fmb_blk_cnt =
            pHWME_FST_T_minus1_mode0[l0srt + 50] & 0xFFFF;

        frm_sta.L1.temporal_mv_diff_sum =
            pHWME_FST_T_minus1_mode0[l1srt + 49];
        frm_sta.L1.fmb_blk_cnt =
            pHWME_FST_T_minus1_mode0[l1srt + 50] >> 16;

        CAM_ULOGMD("\nL0 S0 statistic info:\n");
        dump_frm_sta_mvs_hier_info(&frm_sta.L0_S0);
        CAM_ULOGMD("\nL0 S1 statistic info:\n");
        dump_frm_sta_mvs_hier_info(&frm_sta.L0_S1);
        CAM_ULOGMD("\nL1 statistic info:\n");
        dump_frm_sta_mvs_hier_info(&frm_sta.L1);
    }
#endif

    memset(pFWME_FST, 0, sizeof(FW_ME_FST));
    if (pHWME_FST_T_minus2_mode0 != NULL && pHWME_FST_T_minus2_mode1 != NULL) {
        MUINT32 total_blk = 0;
        MUINT32 total_Lhv_cnt = 0;
        FW_ME_FST* output_reg = pFWME_FST;
        FRM_STA_MVP MVP_sta_s1;

        memset(&MVP_sta_s1, 0, sizeof(FRM_STA_MVP));

        output_reg->fb_mode = pNVRAM_FW_ME->FB_MODE;
        MVP_sta_s1.SadDOG = pHWME_FST_T_minus2_mode1[64];
        MVP_sta_s1.MvVar = pHWME_FST_T_minus2_mode1[65];
        MVP_sta_s1.MvEdge = pHWME_FST_T_minus2_mode1[66];
        MVP_sta_s1.FrmConf = pHWME_FST_T_minus2_mode1[67];

        MVP_sta_s1.FallbackStatus.Fg_Lmvar_Lfmb_Lhv_cnt =
            pHWME_FST_T_minus2_mode1[68] & 0xFFFF;
        MVP_sta_s1.FallbackStatus.Fg_Lmvar_Lfmb_Hhv_cnt =
            pHWME_FST_T_minus2_mode1[68] >> 16;
        MVP_sta_s1.FallbackStatus.Fg_Lmvar_Hfmb_Lhv_cnt =
            pHWME_FST_T_minus2_mode1[69] & 0xFFFF;
        MVP_sta_s1.FallbackStatus.Fg_Lmvar_Hfmb_Hhv_cnt =
            pHWME_FST_T_minus2_mode1[69] >> 16;
        MVP_sta_s1.FallbackStatus.Fg_Hmvar_Lfmb_Lhv_cnt =
            pHWME_FST_T_minus2_mode1[70] & 0xFFFF;
        MVP_sta_s1.FallbackStatus.Fg_Hmvar_Lfmb_Hhv_cnt =
            pHWME_FST_T_minus2_mode1[70] >> 16;
        MVP_sta_s1.FallbackStatus.Fg_Hmvar_Hfmb_Lhv_cnt =
            pHWME_FST_T_minus2_mode1[71] & 0xFFFF;
        MVP_sta_s1.FallbackStatus.Fg_Hmvar_Hfmb_Hhv_cnt =
            pHWME_FST_T_minus2_mode1[71] >> 16;

        MVP_sta_s1.FallbackStatus.Bg_Lmvar_Lfmb_Lhv_cnt =
            pHWME_FST_T_minus2_mode1[72] & 0xFFFF;
        MVP_sta_s1.FallbackStatus.Bg_Lmvar_Lfmb_Hhv_cnt =
            pHWME_FST_T_minus2_mode1[72] >> 16;
        MVP_sta_s1.FallbackStatus.Bg_Lmvar_Hfmb_Lhv_cnt =
            pHWME_FST_T_minus2_mode1[73] & 0xFFFF;
        MVP_sta_s1.FallbackStatus.Bg_Lmvar_Hfmb_Hhv_cnt =
            pHWME_FST_T_minus2_mode1[73] >> 16;
        MVP_sta_s1.FallbackStatus.Bg_Hmvar_Lfmb_Lhv_cnt =
            pHWME_FST_T_minus2_mode1[74] & 0xFFFF;
        MVP_sta_s1.FallbackStatus.Bg_Hmvar_Lfmb_Hhv_cnt =
            pHWME_FST_T_minus2_mode1[74] >> 16;
        MVP_sta_s1.FallbackStatus.Bg_Hmvar_Hfmb_Lhv_cnt =
            pHWME_FST_T_minus2_mode1[75] & 0xFFFF;
        MVP_sta_s1.FallbackStatus.Bg_Hmvar_Hfmb_Hhv_cnt =
            pHWME_FST_T_minus2_mode1[75] >> 16;

        total_Lhv_cnt = MVP_sta_s1.FallbackStatus.Fg_Lmvar_Lfmb_Lhv_cnt +
                        MVP_sta_s1.FallbackStatus.Fg_Lmvar_Hfmb_Lhv_cnt +
                        MVP_sta_s1.FallbackStatus.Fg_Hmvar_Lfmb_Lhv_cnt +
                        MVP_sta_s1.FallbackStatus.Fg_Hmvar_Hfmb_Lhv_cnt +
                        MVP_sta_s1.FallbackStatus.Bg_Lmvar_Lfmb_Lhv_cnt +
                        MVP_sta_s1.FallbackStatus.Bg_Lmvar_Hfmb_Lhv_cnt +
                        MVP_sta_s1.FallbackStatus.Bg_Hmvar_Lfmb_Lhv_cnt +
                        MVP_sta_s1.FallbackStatus.Bg_Hmvar_Hfmb_Lhv_cnt;

        for (MINT32 i = 0; i < 16; i++) {
            MUINT32* temp = &(MVP_sta_s1.FallbackStatus.Bg_Lmvar_Lfmb_Lhv_cnt);
            total_blk += temp[i];
        }

        for (MINT32 i = 0; i < 12; i++) {
            MVP_sta_s1.mv_x_hist[2 * i] =                     \
                pHWME_FST_T_minus2_mode1[76 + i] & 0xFFFF;    \
            MVP_sta_s1.mv_x_hist[2 * i + 1] =                 \
                pHWME_FST_T_minus2_mode1[76 + i] >> 16;
        }
        for (MINT32 i = 0; i < 8; i++) {
            MVP_sta_s1.mv_y_hist[2 * i] =                     \
                pHWME_FST_T_minus2_mode1[88 + i] & 0xFFFF;    \
            MVP_sta_s1.mv_y_hist[2 * i + 1] =                 \
                pHWME_FST_T_minus2_mode1[88 + i] >> 16;       \
            MVP_sta_s1.mv_edge_x_hist[2 * i] =                \
                pHWME_FST_T_minus2_mode1[96 + i] & 0xFFFF;    \
            MVP_sta_s1.mv_edge_x_hist[2 * i + 1] =            \
                pHWME_FST_T_minus2_mode1[96 + i] >> 16;       \
            MVP_sta_s1.mv_edge_y_hist[2 * i] =                \
                pHWME_FST_T_minus2_mode1[104 + i] & 0xFFFF;   \
            MVP_sta_s1.mv_edge_y_hist[2 * i + 1] =            \
                pHWME_FST_T_minus2_mode1[104 + i] >> 16;
        }
        MINT32 sad_sum_texture = \
            pHWME_FST_T_minus2_mode1[13];           // lv0 low texture
        MINT32 blk_cnt_texture =
            pHWME_FST_T_minus2_mode1[57] & 0xFFFF;  // lv0 low texture
        MINT32 avg_sad = 0;                         // lv0 low texture

        if (blk_cnt_texture == 0) {
            avg_sad = 0;
        } else {
            avg_sad =                                                         \
            ((sad_sum_texture + (blk_cnt_texture >> 1)) / blk_cnt_texture)    \
            - pNVRAM_FW_ME->AVG_SAD_OFFSET;
        }

        if (avg_sad <= 0)
            output_reg->mmg_match_sad_lvl = 0;
        else if (avg_sad <= 200)
            output_reg->mmg_match_sad_lvl = 1;
        else if (avg_sad <= 400)
            output_reg->mmg_match_sad_lvl = 2;
        else if (avg_sad <= 600)
            output_reg->mmg_match_sad_lvl = 3;
        else if (avg_sad <= 800)
            output_reg->mmg_match_sad_lvl = 4;
        else if (avg_sad <= 1000)
            output_reg->mmg_match_sad_lvl = 5;
        else if (avg_sad <= 1200)
            output_reg->mmg_match_sad_lvl = 6;
        else if (avg_sad <= 1500)
            output_reg->mmg_match_sad_lvl = 7;
        else if (avg_sad <= 1800)
            output_reg->mmg_match_sad_lvl = 8;
        else if (avg_sad <= 2100)
            output_reg->mmg_match_sad_lvl = 9;
        else if (avg_sad <= 2400)
            output_reg->mmg_match_sad_lvl = 10;
        else if (avg_sad <= 2700)
            output_reg->mmg_match_sad_lvl = 11;
        else if (avg_sad <= 3000)
            output_reg->mmg_match_sad_lvl = 12;
        else
            output_reg->mmg_match_sad_lvl = 13;

        // Fixed mount
        if (pMMG_FBFST != NULL && pMMG_FBFST->still_camera == 1) {
            float target_index =
            static_cast<float>(MVP_sta_s1.FallbackStatus.Bg_Hmvar_Lfmb_Lhv_cnt
            + MVP_sta_s1.FallbackStatus.Fg_Hmvar_Lfmb_Lhv_cnt) / total_Lhv_cnt;
            // float target_index = static_cast<float>(
            // MVP_sta_s1.FallbackStatus.Bg_Hmvar_Lfmb_Lhv_cnt
            // + MVP_sta_s1.FallbackStatus.Fg_Hmvar_Lfmb_Lhv_cnt) / total_blk;
            if (target_index >= fHIGH_MVVAR_THD) {
                output_reg->fb_lvl = 1;        // fallback to zero
                output_reg->tnr_fb_lvl = 255;  // TBD
                output_reg->me_gmm_lvl = 256;
            } else {
                output_reg->fb_lvl = 0;  // 0~1
                output_reg->tnr_fb_lvl =
                    255 -
                    static_cast<MUINT32>(((fHIGH_MVVAR_THD - target_index) /
                        fHIGH_MVVAR_THD) * 255 + 0.5);
                output_reg->me_gmm_lvl =
                    256 -
                    static_cast<MUINT32>(((fHIGH_MVVAR_THD - target_index) /
                        fHIGH_MVVAR_THD) * 255 + 0.5);
            }
        } else {
        // Hand held
            if (pNVRAM_FW_ME->FB_HANDHELD_EN) {  // e.g. iso > 6000
                float target_index = static_cast<float>(                      \
                    MVP_sta_s1.FallbackStatus.Bg_Lmvar_Lfmb_Lhv_cnt)          \
                    / total_Lhv_cnt;
                // float target_index =
                // static_cast<float>(MVP_sta_s1.FallbackStatus.Bg_Lmvar_Lfmb_Lhv_cnt)
                // / total_blk;
                if (target_index <= fBG_MVVAR_H_THD                           \
                    && target_index > fBG_MVVAR_M_THD) {
                    output_reg->fb_lvl = 0;
                    output_reg->tnr_fb_lvl =
                      static_cast<MUINT32>(((fBG_MVVAR_H_THD - target_index) /
                      (fBG_MVVAR_H_THD - fBG_MVVAR_M_THD)) * 128 + 0.5);
                    output_reg->me_gmm_lvl =
                      static_cast<MUINT32>(((fBG_MVVAR_H_THD - target_index) /
                      (fBG_MVVAR_H_THD - fBG_MVVAR_M_THD)) * 128 + 0.5);
                } else if (target_index <= fBG_MVVAR_M_THD &&
                    target_index > fBG_MVVAR_L_THD) {
                    output_reg->fb_lvl = 0;
                    output_reg->tnr_fb_lvl =
                        255 - static_cast<MUINT32>((
                        (target_index - fBG_MVVAR_L_THD) /
                        (fBG_MVVAR_M_THD - fBG_MVVAR_L_THD)) * 128 + 0.5);
                    output_reg->me_gmm_lvl =
                        256 - static_cast<MUINT32>((
                        (target_index - fBG_MVVAR_L_THD) /
                        (fBG_MVVAR_M_THD - fBG_MVVAR_L_THD)) * 128 + 0.5);
                } else if (fBG_MVVAR_L_THD >= target_index) {
                    output_reg->fb_lvl = output_reg->fb_mode;
                    output_reg->tnr_fb_lvl = 255;
                    output_reg->me_gmm_lvl = 256;
                } else {
                    output_reg->fb_lvl = 0;
                    output_reg->tnr_fb_lvl = 0;
                    output_reg->me_gmm_lvl = 0;
                }
            } else {
                output_reg->fb_lvl = 0;
                output_reg->tnr_fb_lvl = 0;
                output_reg->me_gmm_lvl = 0;
            }
        }

        if (output_reg->fb_lvl > 0) {
            output_reg->fb_duration = FBD_DURATION + 1;
        } else {
            output_reg->fb_duration = 0;
            output_reg->tnr_fb_lvl = 0;
            // output_reg->me_gmm_lvl = 0;
        }

        // CAM_ULOGMD("FW_ME end!\n");
    }
}

void fw_me_entry(ISP_HW_ME_T* pHWME_REG,
                 FW_ME_FST* pFWME_FST,
                 const isp_fwme_Param* const pNVRAM_FW_ME,
                 const isp_fwmecfgbi_Param* const pNVRAM_FW_ME_CFG_BI,
                 const isp_fwmecfgbs_Param* const pNVRAM_FW_ME_CFG_BS,
                 const MUINT32* const pHWME_FST_T_minus2_mode0,
                 const MUINT32* const pHWME_FST_T_minus2_mode1,
                 const FB_FST* const pMMG_FBFST,
                 const FW_ME_FST* const pFWME_FST_T_minus1,
                 const FW_ME_TCY_FST_T* const pTCY_FST,
                 const WPE_FST* const pWPE_FST,
                 const MMG_RST* const pMMG_RST,
                 const MUINT32* const pHWME_FST_T_mode0,
                 const fwme_system_info* const pfwme_system_info,
                 FW_ME_EXIF* pEXIF) {
    if (pfwme_system_info != NULL && pfwme_system_info->mock_en) {
        fw_me_update_mock_mode(pHWME_REG);
    } else {
        if (pMMG_RST == NULL && pHWME_FST_T_mode0 == NULL) {
            // mode 0
            fw_me_update_me_mode0(pHWME_REG, pFWME_FST, pNVRAM_FW_ME,
                pNVRAM_FW_ME_CFG_BI, pNVRAM_FW_ME_CFG_BS,
                pHWME_FST_T_minus2_mode0, pHWME_FST_T_minus2_mode1,
                pMMG_FBFST, pFWME_FST_T_minus1, pTCY_FST, pWPE_FST);
        } else {
            // mode 1
            fw_me_update_me_mode1(pHWME_REG, pMMG_RST, pHWME_FST_T_mode0);
        }
        // adb command
        fw_me_adb(pHWME_REG, pNVRAM_FW_ME_CFG_BI, pNVRAM_FW_ME_CFG_BS);
    }

    // set EXIF data
    if (pEXIF != NULL) {
        memcpy(&(pEXIF->me_cfg_bs), pNVRAM_FW_ME_CFG_BS,
               sizeof(isp_fwmecfgbs_Param));
        memcpy(&(pEXIF->me_cfg_bi), pNVRAM_FW_ME_CFG_BI,
               sizeof(isp_fwmecfgbi_Param));
        memcpy(&(pEXIF->me), pNVRAM_FW_ME, sizeof(isp_fwme_Param));
        if (pfwme_system_info != NULL) {
            memcpy(&(pEXIF->system_info), pfwme_system_info,
                sizeof(fwme_system_info));
        }
    }
}

void fw_me_update_me_mode0_part1(
    ISP_HW_ME_T* pHW_ME_REG,
    const isp_fwmecfgbi_Param* const pNVRAM_FW_ME_CFG_BI) {
    pHW_ME_REG->me_top.bits.ME_FNL_MV_FLT_EN =
        pNVRAM_FW_ME_CFG_BI->ME_FNL_MV_FLT_EN;
    pHW_ME_REG->me_top.bits.ME_SLK_EN =
        pNVRAM_FW_ME_CFG_BI->ME_SLK_EN;
    pHW_ME_REG->me_conf_ctrl.bits.ME_CONF_FORCE_VAL =
        pNVRAM_FW_ME_CFG_BI->ME_CONF_FORCE_VAL;
    pHW_ME_REG->me_conf_ctrl.bits.ME_CONF_FORCE_EN =
        pNVRAM_FW_ME_CFG_BI->ME_CONF_FORCE_EN;
    pHW_ME_REG->me_conf_ctrl.bits.ME_CONF_LPF_BYPASS =
        pNVRAM_FW_ME_CFG_BI->ME_CONF_LPF_BYPASS;
    pHW_ME_REG->me_conf_ctrl.bits.ME_CONF_DLT_BYPASS =
        pNVRAM_FW_ME_CFG_BI->ME_CONF_DLT_BYPASS;
    pHW_ME_REG->me_conf_ctrl.bits.ME_CONF_RM_OTL_BYPASS =
        pNVRAM_FW_ME_CFG_BI->ME_CONF_RM_OTL_BYPASS;
    pHW_ME_REG->me_conf_ctrl.bits.ME_CONF_MV_FLT_EN =
        pNVRAM_FW_ME_CFG_BI->ME_CONF_MV_FLT_EN;
    pHW_ME_REG->me_conf_ctrl.bits.ME_CONF_MV_EDGE_EN =
        pNVRAM_FW_ME_CFG_BI->ME_CONF_MV_EDGE_EN;
    pHW_ME_REG->me_conf_ctrl.bits.ME_CONF_HARRIS_EN =
        pNVRAM_FW_ME_CFG_BI->ME_CONF_HARRIS_EN;
    pHW_ME_REG->me_conf_ctrl.bits.ME_CONF_MV_EN =
        pNVRAM_FW_ME_CFG_BI->ME_CONF_MV_EN;
    pHW_ME_REG->me_conf_ctrl.bits.ME_CONF_SAD_EN =
        pNVRAM_FW_ME_CFG_BI->ME_CONF_SAD_EN;

    pHW_ME_REG->me_conf_mv_blk_edge_1.bits.ME_CONF_MV_BLK_EDGE_WD =
        pNVRAM_FW_ME_CFG_BI->ME_CONF_MV_BLK_EDGE_WD;
    pHW_ME_REG->me_conf_mv_blk_edge_1.bits.ME_CONF_MV_BLK_EDGE_TH =
        pNVRAM_FW_ME_CFG_BI->ME_CONF_MV_BLK_EDGE_TH;
    pHW_ME_REG->me_conf_mv_blk_edge_2.bits.ME_CONF_MV_BLK_EDGE_EXT_THD0 =
        pNVRAM_FW_ME_CFG_BI->ME_CONF_MV_BLK_EDGE_EXT_THD0;
    pHW_ME_REG->me_conf_mv_blk_edge_2.bits.ME_CONF_MV_BLK_EDGE_EXT_THD1 =
        pNVRAM_FW_ME_CFG_BI->ME_CONF_MV_BLK_EDGE_EXT_THD1;
    pHW_ME_REG->me_conf_mv_blk_edge_2.bits.ME_CONF_MV_BLK_EDGE_EXT_THD2 =
        pNVRAM_FW_ME_CFG_BI->ME_CONF_MV_BLK_EDGE_EXT_THD2;
    pHW_ME_REG->me_conf_mv_blk_edge_3.bits.ME_CONF_MV_BLK_EDGE_COP_THD0 =
        pNVRAM_FW_ME_CFG_BI->ME_CONF_MV_BLK_EDGE_COP_THD0;
    pHW_ME_REG->me_conf_mv_blk_edge_3.bits.ME_CONF_MV_BLK_EDGE_COP_THD1 =
        pNVRAM_FW_ME_CFG_BI->ME_CONF_MV_BLK_EDGE_COP_THD1;
    pHW_ME_REG->me_conf_mv_blk_edge_3.bits.ME_CONF_MV_BLK_EDGE_COP_THD2 =
        pNVRAM_FW_ME_CFG_BI->ME_CONF_MV_BLK_EDGE_COP_THD2;

    pHW_ME_REG->me_conf_param1.bits.ME_CONF_OLT_CNT_TH =
        pNVRAM_FW_ME_CFG_BI->ME_CONF_OLT_CNT_TH;
    pHW_ME_REG->me_conf_param1.bits.ME_CONF_OLT_IDX_TH =
        pNVRAM_FW_ME_CFG_BI->ME_CONF_OLT_IDX_TH;
    pHW_ME_REG->me_conf_param1.bits.ME_CONF_DIL_CNT_TH =
        pNVRAM_FW_ME_CFG_BI->ME_CONF_DIL_CNT_TH;
    pHW_ME_REG->me_conf_param1.bits.ME_CONF_DIL_DST2ADJ_TH =
        pNVRAM_FW_ME_CFG_BI->ME_CONF_DIL_DST2ADJ_TH;
    pHW_ME_REG->me_conf_param1.bits.ME_CONF_DIL_DST1ADJ_TH =
        pNVRAM_FW_ME_CFG_BI->ME_CONF_DIL_DST1ADJ_TH;
    pHW_ME_REG->me_conf_param1.bits.ME_CONF_IDX2VAL_OFS =
        pNVRAM_FW_ME_CFG_BI->ME_CONF_IDX2VAL_OFS;
    pHW_ME_REG->me_conf_param2.bits.ME_CONF_IDX2VAL_SLP =
        pNVRAM_FW_ME_CFG_BI->ME_CONF_IDX2VAL_SLP;

    pHW_ME_REG->me_me_curr_blk_candidate_ctrl.bits.ME_ZERO_CANDIDATE_EN =
        pNVRAM_FW_ME_CFG_BI->ME_ZERO_CANDIDATE_EN;
    pHW_ME_REG->me_me_curr_blk_candidate_ctrl.bits.ME_AVGE_CANDIDATE_EN =
        pNVRAM_FW_ME_CFG_BI->ME_AVGE_CANDIDATE_EN;
    pHW_ME_REG->me_me_curr_blk_candidate_ctrl.bits.ME_HIER_CANDIDATE_EN =
        pNVRAM_FW_ME_CFG_BI->ME_HIER_CANDIDATE_EN;
    pHW_ME_REG->me_me_curr_blk_candidate_ctrl.bits.ME_MV_PNLTY_EN =
        pNVRAM_FW_ME_CFG_BI->ME_MV_PNLTY_EN;
    pHW_ME_REG->me_me_curr_blk_candidate_ctrl.bits.ME_ADAPTIVE_ZERO_PNLTY_EN =
        pNVRAM_FW_ME_CFG_BI->ME_ADAPTIVE_ZERO_PNLTY_EN;
    pHW_ME_REG->me_me_curr_blk_candidate_ctrl.bits.ME_ADAPTIVE_AVGE_PNLTY_EN =
        pNVRAM_FW_ME_CFG_BI->ME_ADAPTIVE_AVGE_PNLTY_EN;
    pHW_ME_REG->me_me_curr_blk_candidate_ctrl.bits.ME_ADAPTIVE_TEMP_PNLTY_EN =
        pNVRAM_FW_ME_CFG_BI->ME_ADAPTIVE_TEMP_PNLTY_EN;
    pHW_ME_REG->me_me_curr_blk_candidate_ctrl.bits.ME_ADAPTIVE_RAND_PNLTY_EN =
        pNVRAM_FW_ME_CFG_BI->ME_ADAPTIVE_RAND_PNLTY_EN;
    pHW_ME_REG->me_me_curr_blk_candidate_ctrl.bits.ME_ADAPTIVE_HIER_PNLTY_EN =
        pNVRAM_FW_ME_CFG_BI->ME_ADAPTIVE_HIER_PNLTY_EN;
}

void fw_me_update_me_mode0_part2(
    ISP_HW_ME_T* pHW_ME_REG,
    const isp_fwmecfgbi_Param* const pNVRAM_FW_ME_CFG_BI) {
    pHW_ME_REG->me_me_l0_curr_blk_cost_ctrl.bits.ME_L0_COST_VAR_THL_SHIFT =
        pNVRAM_FW_ME_CFG_BI->ME_L0_COST_VAR_THL_SHIFT;
    pHW_ME_REG->me_me_l0_curr_blk_cost_ctrl.bits.ME_L0_COST_VAR_THL =
        pNVRAM_FW_ME_CFG_BI->ME_L0_COST_VAR_THL;
    pHW_ME_REG->me_me_l0_curr_blk_cost_ctrl.bits.ME_L0_COST_VAR_STP =
        pNVRAM_FW_ME_CFG_BI->ME_L0_COST_VAR_STP;
    pHW_ME_REG->me_me_l0_curr_blk_ctrl_1.bits.ME_L0_VAR_COR_TH =
        pNVRAM_FW_ME_CFG_BI->ME_L0_VAR_COR_TH;
    pHW_ME_REG->me_me_l0_curr_blk_ctrl_1.bits.ME_L0_EDGE_PENLTY_TH =
        pNVRAM_FW_ME_CFG_BI->ME_L0_EDGE_PENLTY_TH;
    pHW_ME_REG->me_me_l0_curr_blk_ctrl_1.bits.ME_L0_SAD_COR_TH =
        pNVRAM_FW_ME_CFG_BI->ME_L0_SAD_COR_TH;
    pHW_ME_REG->me_me_l0_curr_blk_ctrl_1.bits.ME_L0_AC_SAD_COR_TH =
        pNVRAM_FW_ME_CFG_BI->ME_L0_AC_SAD_COR_TH;
    pHW_ME_REG->me_me_l0_curr_blk_ctrl_1.bits.ME_L0_CENSUS_TH =
        pNVRAM_FW_ME_CFG_BI->ME_L0_CENSUS_TH;
    pHW_ME_REG->me_me_l0_rand_pnlty_ctrl.bits.ME_L0_RAND_SAD_PENLTY =
        pNVRAM_FW_ME_CFG_BI->ME_L0_RAND_SAD_PENLTY;
    pHW_ME_REG->me_me_l0_rand_pnlty_ctrl.bits.ME_L0_RND_GAIN =
        pNVRAM_FW_ME_CFG_BI->ME_L0_RND_GAIN;
    pHW_ME_REG->me_me_l0_rand_pnlty_ctrl.bits.ME_L0_RND_PENLTY_HARRIS_WT =
        pNVRAM_FW_ME_CFG_BI->ME_L0_RND_PENLTY_HARRIS_WT;
    pHW_ME_REG->me_me_l0_avg_pnlty_ctrl_1.bits.ME_L0_AVG_PENLTY_CTRL_DIST =
        pNVRAM_FW_ME_CFG_BI->ME_L0_AVG_PENLTY_CTRL_DIST;
    pHW_ME_REG->me_me_l0_avg_pnlty_ctrl_1.bits.ME_L0_AVG_PENLTY_CTRL_FLAT =
        pNVRAM_FW_ME_CFG_BI->ME_L0_AVG_PENLTY_CTRL_FLAT;
    pHW_ME_REG->me_me_l0_avg_pnlty_ctrl_1.bits.ME_L0_AVG_1ST_PENLTY =
        pNVRAM_FW_ME_CFG_BI->ME_L0_AVG_1ST_PENLTY;
    pHW_ME_REG->me_me_l0_avg_pnlty_ctrl_1.bits.ME_L0_AVG_2ND_PENLTY =
        pNVRAM_FW_ME_CFG_BI->ME_L0_AVG_2ND_PENLTY;
    pHW_ME_REG->me_me_l0_tmpr_pnlty_ctrl_1.bits.ME_L0_TMPR_SAD_GAIN =
        pNVRAM_FW_ME_CFG_BI->ME_L0_TMPR_SAD_GAIN;
    pHW_ME_REG->me_me_l0_tmpr_pnlty_ctrl_1.bits.ME_L0_TMPR_SAD_PENLTY =
        pNVRAM_FW_ME_CFG_BI->ME_L0_TMPR_SAD_PENLTY;
    pHW_ME_REG->me_me_l0_tmpr_pnlty_ctrl_1.bits.ME_L0_TMPR_2ND_PENLTY =
        pNVRAM_FW_ME_CFG_BI->ME_L0_TMPR_2ND_PENLTY;
    pHW_ME_REG->me_me_l0_hier_pnlty_ctrl.bits.ME_L0_HIER_SAD_PENLTY =
        pNVRAM_FW_ME_CFG_BI->ME_L0_HIER_SAD_PENLTY;
    pHW_ME_REG->me_me_l0_hier_pnlty_ctrl.bits.ME_L0_HIER_GAIN =
        pNVRAM_FW_ME_CFG_BI->ME_L0_HIER_GAIN;
    pHW_ME_REG->me_me_l0_mv_pnlty_ctrl.bits.ME_L0_MVPNLTY_SEL =
        pNVRAM_FW_ME_CFG_BI->ME_L0_MVPNLTY_SEL;
    pHW_ME_REG->me_me_l0_mv_pnlty_ctrl.bits.ME_L0_MVPNLTY_CLIP_EN =
        pNVRAM_FW_ME_CFG_BI->ME_L0_MVPNLTY_CLIP_EN;
    pHW_ME_REG->me_me_l0_mv_pnlty_ctrl.bits.ME_L0_MVPNLTY_CLIP_TH =
        pNVRAM_FW_ME_CFG_BI->ME_L0_MVPNLTY_CLIP_TH;

    pHW_ME_REG->me_me_l1_curr_blk_cost_ctrl.bits.ME_L1_COST_VAR_THL_SHIFT =
        pNVRAM_FW_ME_CFG_BI->ME_L1_COST_VAR_THL_SHIFT;
    pHW_ME_REG->me_me_l1_curr_blk_cost_ctrl.bits.ME_L1_COST_VAR_THL =
        pNVRAM_FW_ME_CFG_BI->ME_L1_COST_VAR_THL;
    pHW_ME_REG->me_me_l1_curr_blk_cost_ctrl.bits.ME_L1_COST_VAR_STP =
        pNVRAM_FW_ME_CFG_BI->ME_L1_COST_VAR_STP;
    pHW_ME_REG->me_me_l1_curr_blk_ctrl_1.bits.ME_L1_VAR_COR_TH =
        pNVRAM_FW_ME_CFG_BI->ME_L1_VAR_COR_TH;
    pHW_ME_REG->me_me_l1_curr_blk_ctrl_1.bits.ME_L1_EDGE_PENLTY_TH =
        pNVRAM_FW_ME_CFG_BI->ME_L1_EDGE_PENLTY_TH;
    pHW_ME_REG->me_me_l1_curr_blk_ctrl_1.bits.ME_L1_SAD_COR_TH =
        pNVRAM_FW_ME_CFG_BI->ME_L1_SAD_COR_TH;
    pHW_ME_REG->me_me_l1_curr_blk_ctrl_1.bits.ME_L1_AC_SAD_COR_TH =
        pNVRAM_FW_ME_CFG_BI->ME_L1_AC_SAD_COR_TH;
    pHW_ME_REG->me_me_l1_curr_blk_ctrl_1.bits.ME_L1_CENSUS_TH =
        pNVRAM_FW_ME_CFG_BI->ME_L1_CENSUS_TH;
    pHW_ME_REG->me_me_l1_rand_pnlty_ctrl.bits.ME_L1_RAND_SAD_PENLTY =
        pNVRAM_FW_ME_CFG_BI->ME_L1_RAND_SAD_PENLTY;
    pHW_ME_REG->me_me_l1_rand_pnlty_ctrl.bits.ME_L1_RND_GAIN =
        pNVRAM_FW_ME_CFG_BI->ME_L1_RND_GAIN;
    pHW_ME_REG->me_me_l1_rand_pnlty_ctrl.bits.ME_L1_RND_PENLTY_HARRIS_WT =
        pNVRAM_FW_ME_CFG_BI->ME_L1_RND_PENLTY_HARRIS_WT;
    pHW_ME_REG->me_me_l1_avg_pnlty_ctrl_1.bits.ME_L1_AVG_PENLTY_CTRL_DIST =
        pNVRAM_FW_ME_CFG_BI->ME_L1_AVG_PENLTY_CTRL_DIST;
    pHW_ME_REG->me_me_l1_avg_pnlty_ctrl_1.bits.ME_L1_AVG_PENLTY_CTRL_FLAT =
        pNVRAM_FW_ME_CFG_BI->ME_L1_AVG_PENLTY_CTRL_FLAT;
    pHW_ME_REG->me_me_l1_avg_pnlty_ctrl_1.bits.ME_L1_AVG_1ST_PENLTY =
        pNVRAM_FW_ME_CFG_BI->ME_L1_AVG_1ST_PENLTY;
    pHW_ME_REG->me_me_l1_avg_pnlty_ctrl_1.bits.ME_L1_AVG_2ND_PENLTY =
        pNVRAM_FW_ME_CFG_BI->ME_L1_AVG_2ND_PENLTY;
    pHW_ME_REG->me_me_l1_tmpr_pnlty_ctrl_1.bits.ME_L1_TMPR_SAD_GAIN =
        pNVRAM_FW_ME_CFG_BI->ME_L1_TMPR_SAD_GAIN;
    pHW_ME_REG->me_me_l1_tmpr_pnlty_ctrl_1.bits.ME_L1_TMPR_SAD_PENLTY =
        pNVRAM_FW_ME_CFG_BI->ME_L1_TMPR_SAD_PENLTY;
    pHW_ME_REG->me_me_l1_tmpr_pnlty_ctrl_1.bits.ME_L1_TMPR_2ND_PENLTY =
        pNVRAM_FW_ME_CFG_BI->ME_L1_TMPR_2ND_PENLTY;
    pHW_ME_REG->me_me_l1_mv_pnlty_ctrl.bits.ME_L1_MVPNLTY_SEL =
        pNVRAM_FW_ME_CFG_BI->ME_L1_MVPNLTY_SEL;
    pHW_ME_REG->me_me_l1_mv_pnlty_ctrl.bits.ME_L1_MVPNLTY_CLIP_EN =
        pNVRAM_FW_ME_CFG_BI->ME_L1_MVPNLTY_CLIP_EN;
    pHW_ME_REG->me_me_l1_mv_pnlty_ctrl.bits.ME_L1_MVPNLTY_CLIP_TH =
        pNVRAM_FW_ME_CFG_BI->ME_L1_MVPNLTY_CLIP_TH;

    pHW_ME_REG->me_me_l1_prepare_mv_ctrl.bits.ME_L1_MV_AVGCAND_DIFF_TH =
        pNVRAM_FW_ME_CFG_BI->ME_L1_MV_AVGCAND_DIFF_TH;
    pHW_ME_REG->me_me_l1_prepare_mv_ctrl.bits.ME_L1_MV_RAND_X_GAIN =
        pNVRAM_FW_ME_CFG_BI->ME_L1_MV_RAND_X_GAIN;
    pHW_ME_REG->me_me_l1_prepare_mv_ctrl.bits.ME_L1_MV_RAND_Y_GAIN =
        pNVRAM_FW_ME_CFG_BI->ME_L1_MV_RAND_Y_GAIN;
    pHW_ME_REG->me_me_search_range.bits.ME_L0_VER_SRCH_RNG =
        pNVRAM_FW_ME_CFG_BI->ME_L0_VER_SRCH_RNG;
    pHW_ME_REG->me_me_search_range.bits.ME_L0_HOR_SRCH_RNG =
        pNVRAM_FW_ME_CFG_BI->ME_L0_HOR_SRCH_RNG;
    pHW_ME_REG->me_me_search_range.bits.ME_L1_VER_SRCH_RNG =
        pNVRAM_FW_ME_CFG_BI->ME_L1_VER_SRCH_RNG;
    pHW_ME_REG->me_me_search_range.bits.ME_L1_HOR_SRCH_RNG =
        pNVRAM_FW_ME_CFG_BI->ME_L1_HOR_SRCH_RNG;
    pHW_ME_REG->me_mvp_search_range.bits.ME_MVP_MMG_VER_SRCH_RNG =
        pNVRAM_FW_ME_CFG_BI->ME_MVP_MMG_VER_SRCH_RNG;
    pHW_ME_REG->me_mvp_search_range.bits.ME_MVP_MMG_HOR_SRCH_RNG =
        pNVRAM_FW_ME_CFG_BI->ME_MVP_MMG_HOR_SRCH_RNG;

    pHW_ME_REG->me_me_fmb_param1.bits.ME_FMB_HIER_EN =
        pNVRAM_FW_ME_CFG_BI->ME_FMB_HIER_EN;
    pHW_ME_REG->me_me_mmg_mvcluster_param0.bits.ME_MV_CLUSTER_THD =
        pNVRAM_FW_ME_CFG_BI->ME_MV_CLUSTER_THD;
    pHW_ME_REG->me_me_mmg_lcnf_param0.bits.ME_MMG_LCNF_FLAT_SCORE =
        pNVRAM_FW_ME_CFG_BI->ME_MMG_LCNF_FLAT_SCORE;
    pHW_ME_REG->me_me_mmg_lcnf_param0.bits.ME_MMG_LCNF_OUTLIER_VAL =
        pNVRAM_FW_ME_CFG_BI->ME_MMG_LCNF_OUTLIER_VAL;
    pHW_ME_REG->me_me_mmg_lcnf_param1.bits.ME_MMG_LCNF_OUTLIER_SCOREX0 =
        pNVRAM_FW_ME_CFG_BI->ME_MMG_LCNF_OUTLIER_SCOREX0;
    pHW_ME_REG->me_me_mmg_lcnf_param2.bits.ME_MMG_LCNF_OUTLIER_SCOREY0 =
        pNVRAM_FW_ME_CFG_BI->ME_MMG_LCNF_OUTLIER_SCOREY0;
    pHW_ME_REG->me_me_mmg_lcnf_param3.bits.ME_MMG_LCNF_INLIER_SCOREX0 =
        pNVRAM_FW_ME_CFG_BI->ME_MMG_LCNF_INLIER_SCOREX0;
    pHW_ME_REG->me_me_mmg_lcnf_param4.bits.ME_MMG_LCNF_INLIER_SCOREY0 =
        pNVRAM_FW_ME_CFG_BI->ME_MMG_LCNF_INLIER_SCOREY0;
    pHW_ME_REG->me_me_mmg_lcnf_param5.bits.ME_MMG_LCNF_SLOPE_B =
        pNVRAM_FW_ME_CFG_BI->ME_MMG_LCNF_SLOPE_B;
    pHW_ME_REG->me_me_mmg_lcnf_param5.bits.ME_MMG_LCNF_B_X0 =
        pNVRAM_FW_ME_CFG_BI->ME_MMG_LCNF_B_X0;
    pHW_ME_REG->me_me_mmg_lcnf_param6.bits.ME_MMG_LCNF_B_Y0 =
        pNVRAM_FW_ME_CFG_BI->ME_MMG_LCNF_B_Y0;
    pHW_ME_REG->me_me_mmg_lcnf_param7.bits.ME_MMG_LCNF_C1_X0 =
        pNVRAM_FW_ME_CFG_BI->ME_MMG_LCNF_C1_X0;
    pHW_ME_REG->me_me_mmg_lcnf_param7.bits.ME_MMG_LCNF_C2_X0 =
        pNVRAM_FW_ME_CFG_BI->ME_MMG_LCNF_C2_X0;
    pHW_ME_REG->me_me_mmg_lcnf_param8.bits.ME_MMG_LCNF_SLOPE_C1 =
        pNVRAM_FW_ME_CFG_BI->ME_MMG_LCNF_SLOPE_C1;
    pHW_ME_REG->me_me_mmg_lcnf_param8.bits.ME_MMG_LCNF_C1_Y0 =
        pNVRAM_FW_ME_CFG_BI->ME_MMG_LCNF_C1_Y0;
    pHW_ME_REG->me_me_mmg_lcnf_param9.bits.ME_MMG_LCNF_SLOPE_C2 =
        pNVRAM_FW_ME_CFG_BI->ME_MMG_LCNF_SLOPE_C2;
    pHW_ME_REG->me_me_mmg_lcnf_param10.bits.ME_MMG_LCNF_C2_Y0 =
        pNVRAM_FW_ME_CFG_BI->ME_MMG_LCNF_C2_Y0;
    pHW_ME_REG->me_me_mmg_lcnf_param11.bits.ME_MMG_LCNF_SLOPE_CSCORE =
        pNVRAM_FW_ME_CFG_BI->ME_MMG_LCNF_SLOPE_CSCORE;
    pHW_ME_REG->me_me_mmg_lcnf_param11.bits.ME_MMG_LCNF_SLOPE_D =
        pNVRAM_FW_ME_CFG_BI->ME_MMG_LCNF_SLOPE_D;
    pHW_ME_REG->me_me_mmg_lcnf_param12.bits.ME_MMG_LCNF_D_Y0 =
        pNVRAM_FW_ME_CFG_BI->ME_MMG_LCNF_D_Y0;
    pHW_ME_REG->me_me_mmg_lcnf_param13.bits.ME_MMG_LCNF_SLOPE_DSCORE =
        pNVRAM_FW_ME_CFG_BI->ME_MMG_LCNF_SLOPE_DSCORE;

    pHW_ME_REG->me_conf_frm_stat1.bits.ME_FRM_LEV_HAR_THD =
        pNVRAM_FW_ME_CFG_BI->ME_FRM_LEV_HAR_THD;
    pHW_ME_REG->me_conf_frm_stat1.bits.ME_FRM_LEV_FMB_THD =
        pNVRAM_FW_ME_CFG_BI->ME_FRM_LEV_FMB_THD;
    pHW_ME_REG->me_conf_frm_stat2.bits.ME_FRM_LEV_MV_VAR_THD =
        pNVRAM_FW_ME_CFG_BI->ME_FRM_LEV_MV_VAR_THD;

    pHW_ME_REG->me_conf_mv.bits.ME_CONF_MV_TH =
        pNVRAM_FW_ME_CFG_BI->ME_CONF_MV_TH;
    pHW_ME_REG->me_conf_mv.bits.ME_CONF_MV_STEP =
        pNVRAM_FW_ME_CFG_BI->ME_CONF_MV_STEP;
    pHW_ME_REG->me_conf_mv.bits.ME_CONF_HARRIS_OFS =
        pNVRAM_FW_ME_CFG_BI->ME_CONF_HARRIS_OFS;
    pHW_ME_REG->me_conf_mv.bits.ME_CONF_MVIDX_BLD_WEIGHT =
        pNVRAM_FW_ME_CFG_BI->ME_CONF_MVIDX_BLD_WEIGHT;
    pHW_ME_REG->me_conf_harris_1.bits.ME_CONF_HARRIS_LUT_0 =
        pNVRAM_FW_ME_CFG_BI->ME_CONF_HARRIS_LUT_0;
    pHW_ME_REG->me_conf_harris_1.bits.ME_CONF_HARRIS_LUT_1 =
        pNVRAM_FW_ME_CFG_BI->ME_CONF_HARRIS_LUT_1;
    pHW_ME_REG->me_conf_harris_1.bits.ME_CONF_HARRIS_LUT_2 =
        pNVRAM_FW_ME_CFG_BI->ME_CONF_HARRIS_LUT_2;
    pHW_ME_REG->me_conf_harris_1.bits.ME_CONF_HARRIS_LUT_3 =
        pNVRAM_FW_ME_CFG_BI->ME_CONF_HARRIS_LUT_3;
    pHW_ME_REG->me_conf_harris_1.bits.ME_CONF_HARRIS_LUT_4 =
        pNVRAM_FW_ME_CFG_BI->ME_CONF_HARRIS_LUT_4;
    pHW_ME_REG->me_conf_harris_1.bits.ME_CONF_HARRIS_LUT_5 =
        pNVRAM_FW_ME_CFG_BI->ME_CONF_HARRIS_LUT_5;
    pHW_ME_REG->me_conf_harris_1.bits.ME_CONF_HARRIS_LUT_6 =
        pNVRAM_FW_ME_CFG_BI->ME_CONF_HARRIS_LUT_6;
    pHW_ME_REG->me_conf_harris_1.bits.ME_CONF_HARRIS_LUT_7 =
        pNVRAM_FW_ME_CFG_BI->ME_CONF_HARRIS_LUT_7;
    pHW_ME_REG->me_conf_harris_2.bits.ME_CONF_HARRIS_LUT_8 =
        pNVRAM_FW_ME_CFG_BI->ME_CONF_HARRIS_LUT_8;
    pHW_ME_REG->me_conf_harris_2.bits.ME_CONF_HARRIS_LUT_9 =
        pNVRAM_FW_ME_CFG_BI->ME_CONF_HARRIS_LUT_9;
    pHW_ME_REG->me_conf_harris_2.bits.ME_CONF_HARRIS_LUT_10 =
        pNVRAM_FW_ME_CFG_BI->ME_CONF_HARRIS_LUT_10;
    pHW_ME_REG->me_conf_harris_2.bits.ME_CONF_HARRIS_LUT_11 =
        pNVRAM_FW_ME_CFG_BI->ME_CONF_HARRIS_LUT_11;
    pHW_ME_REG->me_conf_harris_2.bits.ME_CONF_HARRIS_LUT_12 =
        pNVRAM_FW_ME_CFG_BI->ME_CONF_HARRIS_LUT_12;
    pHW_ME_REG->me_conf_harris_2.bits.ME_CONF_HARRIS_LUT_13 =
        pNVRAM_FW_ME_CFG_BI->ME_CONF_HARRIS_LUT_13;
    pHW_ME_REG->me_conf_harris_2.bits.ME_CONF_HARRIS_LUT_14 =
        pNVRAM_FW_ME_CFG_BI->ME_CONF_HARRIS_LUT_14;
    pHW_ME_REG->me_conf_harris_2.bits.ME_CONF_HARRIS_LUT_15 =
        pNVRAM_FW_ME_CFG_BI->ME_CONF_HARRIS_LUT_15;
    pHW_ME_REG->me_conf_harris_3.bits.ME_CONF_HARRIS_LUT_16 =
        pNVRAM_FW_ME_CFG_BI->ME_CONF_HARRIS_LUT_16;
    pHW_ME_REG->me_conf_sad.bits.ME_CONF_SAD_TH =
        pNVRAM_FW_ME_CFG_BI->ME_CONF_SAD_TH;
    pHW_ME_REG->me_conf_sad.bits.ME_CONF_SAD_STEP =
        pNVRAM_FW_ME_CFG_BI->ME_CONF_SAD_STEP;
    pHW_ME_REG->me_conf_sad.bits.ME_CONF_SAD_MVVAR_THD =
        pNVRAM_FW_ME_CFG_BI->ME_CONF_SAD_MVVAR_THD;
    pHW_ME_REG->me_conf_sad.bits.ME_CONF_SAD_DOG =
        pNVRAM_FW_ME_CFG_BI->ME_CONF_SAD_DOG;
    pHW_ME_REG->me_conf_slk_sad_1.bits.ME_SAD_STEP_THD0 =
        pNVRAM_FW_ME_CFG_BI->ME_SAD_STEP_THD0;
    pHW_ME_REG->me_conf_slk_sad_1.bits.ME_SAD_STEP_THD1 =
        pNVRAM_FW_ME_CFG_BI->ME_SAD_STEP_THD1;
    pHW_ME_REG->me_conf_slk_sad_1.bits.ME_SAD_STEP_THD2 =
        pNVRAM_FW_ME_CFG_BI->ME_SAD_STEP_THD2;
    pHW_ME_REG->me_conf_slk_sad_1.bits.ME_SAD_STEP_THD3 =
        pNVRAM_FW_ME_CFG_BI->ME_SAD_STEP_THD3;
    pHW_ME_REG->me_conf_slk_sad_2.bits.ME_SAD_STEP_THD4 =
        pNVRAM_FW_ME_CFG_BI->ME_SAD_STEP_THD4;
    pHW_ME_REG->me_conf_slk_sad_2.bits.ME_SAD_THD0 =
        pNVRAM_FW_ME_CFG_BI->ME_SAD_THD0;
    pHW_ME_REG->me_conf_slk_sad_2.bits.ME_SAD_THD1 =
        pNVRAM_FW_ME_CFG_BI->ME_SAD_THD1;
    pHW_ME_REG->me_conf_slk_sad_2.bits.ME_SAD_THD2 =
        pNVRAM_FW_ME_CFG_BI->ME_SAD_THD2;
    pHW_ME_REG->me_conf_slk_sad_3.bits.ME_SAD_THD3 =
        pNVRAM_FW_ME_CFG_BI->ME_SAD_THD3;
    pHW_ME_REG->me_conf_slk_sad_3.bits.ME_SAD_THD4 =
        pNVRAM_FW_ME_CFG_BI->ME_SAD_THD4;
    pHW_ME_REG->me_mv_fil.bits.ME_MV_BLD_HAR_TH0 =
        pNVRAM_FW_ME_CFG_BI->ME_MV_BLD_HAR_TH0;
    pHW_ME_REG->me_mv_fil.bits.ME_MV_BLD_HAR_TH1 =
        pNVRAM_FW_ME_CFG_BI->ME_MV_BLD_HAR_TH1;
    pHW_ME_REG->me_mv_fil.bits.ME_MV_MIN_MVFLT_WT =
        pNVRAM_FW_ME_CFG_BI->ME_MV_MIN_MVFLT_WT;
    pHW_ME_REG->me_mv_fil.bits.ME_MV_FLT_TB_SEL =
        pNVRAM_FW_ME_CFG_BI->ME_MV_FLT_TB_SEL;
    pHW_ME_REG->me_mv_bld_slf_wt_0.bits.ME_MV_BLD_SLF_WT_00 =
        pNVRAM_FW_ME_CFG_BI->ME_MV_BLD_SLF_WT_00;
    pHW_ME_REG->me_mv_bld_slf_wt_0.bits.ME_MV_BLD_SLF_WT_01 =
        pNVRAM_FW_ME_CFG_BI->ME_MV_BLD_SLF_WT_01;
    pHW_ME_REG->me_mv_bld_slf_wt_0.bits.ME_MV_BLD_SLF_WT_02 =
        pNVRAM_FW_ME_CFG_BI->ME_MV_BLD_SLF_WT_02;
    pHW_ME_REG->me_mv_bld_slf_wt_0.bits.ME_MV_BLD_SLF_WT_03 =
        pNVRAM_FW_ME_CFG_BI->ME_MV_BLD_SLF_WT_03;
    pHW_ME_REG->me_mv_bld_slf_wt_1.bits.ME_MV_BLD_SLF_WT_04 =
        pNVRAM_FW_ME_CFG_BI->ME_MV_BLD_SLF_WT_04;
    pHW_ME_REG->me_mv_bld_slf_wt_1.bits.ME_MV_BLD_SLF_WT_05 =
        pNVRAM_FW_ME_CFG_BI->ME_MV_BLD_SLF_WT_05;
    pHW_ME_REG->me_mv_bld_slf_wt_1.bits.ME_MV_BLD_SLF_WT_06 =
        pNVRAM_FW_ME_CFG_BI->ME_MV_BLD_SLF_WT_06;
    pHW_ME_REG->me_mv_bld_slf_wt_1.bits.ME_MV_BLD_SLF_WT_07 =
        pNVRAM_FW_ME_CFG_BI->ME_MV_BLD_SLF_WT_07;
    pHW_ME_REG->me_mv_bld_slf_wt_2.bits.ME_MV_BLD_SLF_WT_08 =
        pNVRAM_FW_ME_CFG_BI->ME_MV_BLD_SLF_WT_08;
    pHW_ME_REG->me_me_l0_curr_blk_ctrl_2.bits.ME_L0_PNLTY_GAIN =
        pNVRAM_FW_ME_CFG_BI->ME_L0_PNLTY_GAIN;
    pHW_ME_REG->me_me_l0_curr_blk_ctrl_2.bits.ME_L0_HARRIS_K =
        pNVRAM_FW_ME_CFG_BI->ME_L0_HARRIS_K;
    pHW_ME_REG->me_me_l0_curr_blk_ctrl_2.bits.ME_L0_ZERO_SAD_PENLTY =
        pNVRAM_FW_ME_CFG_BI->ME_L0_ZERO_SAD_PENLTY;
    pHW_ME_REG->me_me_l0_denoise_ctrl1.bits.ME_L0_BLK_DENOISE_EN =
        pNVRAM_FW_ME_CFG_BI->ME_L0_BLK_DENOISE_EN;
    pHW_ME_REG->me_me_l0_denoise_ctrl1.bits.ME_L0_BLK_DENOISE_VAR_TCY_GAIN =
        pNVRAM_FW_ME_CFG_BI->ME_L0_BLK_DENOISE_VAR_TCY_GAIN;
    pHW_ME_REG->me_me_l0_denoise_ctrl1.bits.ME_L0_BLK_DENOISE_VAR_SLK_LOG2 =
        pNVRAM_FW_ME_CFG_BI->ME_L0_BLK_DENOISE_VAR_SLK_LOG2;
    pHW_ME_REG->me_me_l0_denoise_ctrl1.bits.ME_L0_BLK_DENOISE_VAR_SLK_0 =
        pNVRAM_FW_ME_CFG_BI->ME_L0_BLK_DENOISE_VAR_SLK_0;
    pHW_ME_REG->me_me_l0_denoise_ctrl1.bits.ME_L0_BLK_DENOISE_VAR_SLK_64 =
        pNVRAM_FW_ME_CFG_BI->ME_L0_BLK_DENOISE_VAR_SLK_64;
    pHW_ME_REG->me_me_l0_denoise_ctrl2.bits.ME_L0_BLK_DENOISE_VAR_SLK_128 =
        pNVRAM_FW_ME_CFG_BI->ME_L0_BLK_DENOISE_VAR_SLK_128;
    pHW_ME_REG->me_me_l0_denoise_ctrl2.bits.ME_L0_BLK_DENOISE_VAR_SLK_192 =
        pNVRAM_FW_ME_CFG_BI->ME_L0_BLK_DENOISE_VAR_SLK_192;
    pHW_ME_REG->me_me_l0_denoise_ctrl2.bits.ME_L0_BLK_DENOISE_VAR_SLK_256 =
        pNVRAM_FW_ME_CFG_BI->ME_L0_BLK_DENOISE_VAR_SLK_256;
    pHW_ME_REG->me_me_l0_denoise_ctrl2.bits.ME_L0_BLK_DENOISE_RESP_SLK_0 =
        pNVRAM_FW_ME_CFG_BI->ME_L0_BLK_DENOISE_RESP_SLK_0;
    pHW_ME_REG->me_me_l0_denoise_ctrl3.bits.ME_L0_BLK_DENOISE_RESP_SLK_32 =
        pNVRAM_FW_ME_CFG_BI->ME_L0_BLK_DENOISE_RESP_SLK_32;
    pHW_ME_REG->me_me_l0_denoise_ctrl3.bits.ME_L0_BLK_DENOISE_RESP_SLK_64 =
        pNVRAM_FW_ME_CFG_BI->ME_L0_BLK_DENOISE_RESP_SLK_64;
    pHW_ME_REG->me_me_l0_denoise_ctrl3.bits.ME_L0_BLK_DENOISE_RESP_SLK_96 =
        pNVRAM_FW_ME_CFG_BI->ME_L0_BLK_DENOISE_RESP_SLK_96;
    pHW_ME_REG->me_me_l0_denoise_ctrl3.bits.ME_L0_BLK_DENOISE_RESP_SLK_128 =
        pNVRAM_FW_ME_CFG_BI->ME_L0_BLK_DENOISE_RESP_SLK_128;
    pHW_ME_REG->me_me_l0_denoise_ctrl4.bits.ME_L0_BLK_DENOISE_RESP_SLK_160 =
        pNVRAM_FW_ME_CFG_BI->ME_L0_BLK_DENOISE_RESP_SLK_160;
    pHW_ME_REG->me_me_l0_denoise_ctrl4.bits.ME_L0_BLK_DENOISE_RESP_SLK_192 =
        pNVRAM_FW_ME_CFG_BI->ME_L0_BLK_DENOISE_RESP_SLK_192;
    pHW_ME_REG->me_me_l0_denoise_ctrl4.bits.ME_L0_BLK_DENOISE_RESP_SLK_224 =
        pNVRAM_FW_ME_CFG_BI->ME_L0_BLK_DENOISE_RESP_SLK_224;
    pHW_ME_REG->me_me_l0_denoise_ctrl4.bits.ME_L0_BLK_DENOISE_RESP_SLK_MAX =
        pNVRAM_FW_ME_CFG_BI->ME_L0_BLK_DENOISE_RESP_SLK_MAX;
    pHW_ME_REG->me_me_l0_denoise_ctrl5.bits.ME_L0_BLK_STILL_RGN_DENOISE_EN =
        pNVRAM_FW_ME_CFG_BI->ME_L0_BLK_STILL_RGN_DENOISE_EN;
    pHW_ME_REG->me_me_l0_denoise_ctrl5.bits.ME_L0_BLK_DENOISE_EDGE_MATCH_GAIN =
        pNVRAM_FW_ME_CFG_BI->ME_L0_BLK_DENOISE_EDGE_MATCH_GAIN;
    pHW_ME_REG->me_me_l1_curr_blk_ctrl_2.bits.ME_L1_PNLTY_GAIN =
        pNVRAM_FW_ME_CFG_BI->ME_L1_PNLTY_GAIN;
    pHW_ME_REG->me_me_l1_curr_blk_ctrl_2.bits.ME_L1_HARRIS_K =
        pNVRAM_FW_ME_CFG_BI->ME_L1_HARRIS_K;
    pHW_ME_REG->me_me_l1_curr_blk_ctrl_2.bits.ME_L1_ZERO_SAD_PENLTY =
        pNVRAM_FW_ME_CFG_BI->ME_L1_ZERO_SAD_PENLTY;
    pHW_ME_REG->me_me_l1_denoise_ctrl1.bits.ME_L1_BLK_DENOISE_EN =
        pNVRAM_FW_ME_CFG_BI->ME_L1_BLK_DENOISE_EN;
    pHW_ME_REG->me_me_l1_denoise_ctrl1.bits.ME_L1_BLK_DENOISE_VAR_TCY_GAIN =
        pNVRAM_FW_ME_CFG_BI->ME_L1_BLK_DENOISE_VAR_TCY_GAIN;
    pHW_ME_REG->me_me_l1_denoise_ctrl1.bits.ME_L1_BLK_DENOISE_VAR_SLK_LOG2 =
        pNVRAM_FW_ME_CFG_BI->ME_L1_BLK_DENOISE_VAR_SLK_LOG2;
    pHW_ME_REG->me_me_l1_denoise_ctrl1.bits.ME_L1_BLK_DENOISE_VAR_SLK_0 =
        pNVRAM_FW_ME_CFG_BI->ME_L1_BLK_DENOISE_VAR_SLK_0;
    pHW_ME_REG->me_me_l1_denoise_ctrl1.bits.ME_L1_BLK_DENOISE_VAR_SLK_64 =
        pNVRAM_FW_ME_CFG_BI->ME_L1_BLK_DENOISE_VAR_SLK_64;
    pHW_ME_REG->me_me_l1_denoise_ctrl2.bits.ME_L1_BLK_DENOISE_VAR_SLK_128 =
        pNVRAM_FW_ME_CFG_BI->ME_L1_BLK_DENOISE_VAR_SLK_128;
    pHW_ME_REG->me_me_l1_denoise_ctrl2.bits.ME_L1_BLK_DENOISE_VAR_SLK_192 =
        pNVRAM_FW_ME_CFG_BI->ME_L1_BLK_DENOISE_VAR_SLK_192;
    pHW_ME_REG->me_me_l1_denoise_ctrl2.bits.ME_L1_BLK_DENOISE_VAR_SLK_256 =
        pNVRAM_FW_ME_CFG_BI->ME_L1_BLK_DENOISE_VAR_SLK_256;
    pHW_ME_REG->me_me_l1_denoise_ctrl2.bits.ME_L1_BLK_DENOISE_RESP_SLK_0 =
        pNVRAM_FW_ME_CFG_BI->ME_L1_BLK_DENOISE_RESP_SLK_0;
    pHW_ME_REG->me_me_l1_denoise_ctrl3.bits.ME_L1_BLK_DENOISE_RESP_SLK_32 =
        pNVRAM_FW_ME_CFG_BI->ME_L1_BLK_DENOISE_RESP_SLK_32;
    pHW_ME_REG->me_me_l1_denoise_ctrl3.bits.ME_L1_BLK_DENOISE_RESP_SLK_64 =
        pNVRAM_FW_ME_CFG_BI->ME_L1_BLK_DENOISE_RESP_SLK_64;
    pHW_ME_REG->me_me_l1_denoise_ctrl3.bits.ME_L1_BLK_DENOISE_RESP_SLK_96 =
        pNVRAM_FW_ME_CFG_BI->ME_L1_BLK_DENOISE_RESP_SLK_96;
    pHW_ME_REG->me_me_l1_denoise_ctrl3.bits.ME_L1_BLK_DENOISE_RESP_SLK_128 =
        pNVRAM_FW_ME_CFG_BI->ME_L1_BLK_DENOISE_RESP_SLK_128;
    pHW_ME_REG->me_me_l1_denoise_ctrl4.bits.ME_L1_BLK_DENOISE_RESP_SLK_160 =
        pNVRAM_FW_ME_CFG_BI->ME_L1_BLK_DENOISE_RESP_SLK_160;
    pHW_ME_REG->me_me_l1_denoise_ctrl4.bits.ME_L1_BLK_DENOISE_RESP_SLK_192 =
        pNVRAM_FW_ME_CFG_BI->ME_L1_BLK_DENOISE_RESP_SLK_192;
    pHW_ME_REG->me_me_l1_denoise_ctrl4.bits.ME_L1_BLK_DENOISE_RESP_SLK_224 =
        pNVRAM_FW_ME_CFG_BI->ME_L1_BLK_DENOISE_RESP_SLK_224;
    pHW_ME_REG->me_me_l1_denoise_ctrl4.bits.ME_L1_BLK_DENOISE_RESP_SLK_MAX =
        pNVRAM_FW_ME_CFG_BI->ME_L1_BLK_DENOISE_RESP_SLK_MAX;
    pHW_ME_REG->me_me_l1_denoise_ctrl5.bits.ME_L1_BLK_STILL_RGN_DENOISE_EN =
        pNVRAM_FW_ME_CFG_BI->ME_L1_BLK_STILL_RGN_DENOISE_EN;
    pHW_ME_REG->me_me_l1_denoise_ctrl5.bits.ME_L1_BLK_DENOISE_EDGE_MATCH_GAIN =
        pNVRAM_FW_ME_CFG_BI->ME_L1_BLK_DENOISE_EDGE_MATCH_GAIN;
    pHW_ME_REG->me_me_mmg_mvcluster_param1.bits.ME_MV_CLUSTER_FMB_THD =
        pNVRAM_FW_ME_CFG_BI->ME_MV_CLUSTER_FMB_THD;
    // pHW_ME_REG->me_me_mmg_rst0.bits.ME_MMG_MM_GLB_CONF
    // = pNVRAM_FW_ME_CFG_BI->ME_MMG_MM_GLB_CONF ;
    pHW_ME_REG->me_me_mmg_rst0.bits.ME_MMG_MV_PNLTY_GAIN =
        pNVRAM_FW_ME_CFG_BI->ME_MMG_MV_PNLTY_GAIN;
    pHW_ME_REG->me_me_mmg_rst1.bits.ME_MMG_CAND_PNLTY =
        pNVRAM_FW_ME_CFG_BI->ME_MMG_CAND_PNLTY;
    pHW_ME_REG->me_me_mmg_rst1.bits.ME_MMG_GLB_CONF_THD =
        pNVRAM_FW_ME_CFG_BI->ME_MMG_GLB_CONF_THD;
    // pHW_ME_REG->me_me_mmg_param0.bits.ME_ITUNE_MMG_BITTRUE_FLAG
    // = pNVRAM_FW_ME_CFG_BI->ME_ITUNE_MMG_BITTRUE_FLAG ;
    pHW_ME_REG->me_me_mmg_param0.bits.ME_MMG_PNLTY_CLIP_GAIN =
        pNVRAM_FW_ME_CFG_BI->ME_MMG_PNLTY_CLIP_GAIN;
    pHW_ME_REG->me_me_mmg_param1.bits.ME_MMG_SLK_SLOPE =
        pNVRAM_FW_ME_CFG_BI->ME_MMG_SLK_SLOPE;
    pHW_ME_REG->me_me_mmg_param1.bits.ME_MMG_SLK_X0 =
        pNVRAM_FW_ME_CFG_BI->ME_MMG_SLK_X0;
    pHW_ME_REG->me_me_mmg_param2.bits.ME_MMG_MATCH_MV_THD =
        pNVRAM_FW_ME_CFG_BI->ME_MMG_MATCH_MV_THD;
}

void fw_me_update_me_mode0_part3(
    ISP_HW_ME_T* pHW_ME_REG,
    const isp_fwmecfgbs_Param* const pNVRAM_FW_ME_CFG_BS) {
    pHW_ME_REG->me_conf_mv_fil.bits.ME_CONF_MV_FIL_TH =
        pNVRAM_FW_ME_CFG_BS->ME_CONF_MV_FIL_TH;
    pHW_ME_REG->me_conf_mv_fil.bits.ME_CONF_MV_FIL_STEP =
        pNVRAM_FW_ME_CFG_BS->ME_CONF_MV_FIL_STEP;
    pHW_ME_REG->me_me_luma_cmps_ctrl.bits.ME_LUMA_CMPS_FUNC =
        pNVRAM_FW_ME_CFG_BS->ME_LUMA_CMPS_FUNC;
    pHW_ME_REG->me_me_luma_cmps_ctrl.bits.ME_LUMA_CMPS_COR_QUARTER =
        pNVRAM_FW_ME_CFG_BS->ME_LUMA_CMPS_COR_QUARTER;
    pHW_ME_REG->me_me_luma_cmps_ctrl.bits.ME_LUMA_CMPS_WT_BIN_TH1 =
        pNVRAM_FW_ME_CFG_BS->ME_LUMA_CMPS_WT_BIN_TH1;
    pHW_ME_REG->me_me_luma_cmps_ctrl.bits.ME_LUMA_CMPS_WT_BIN_TH2 =
        pNVRAM_FW_ME_CFG_BS->ME_LUMA_CMPS_WT_BIN_TH2;
    pHW_ME_REG->me_me_curr_blk_ctrl_1.bits.ME_MV_SORT_EN =
        pNVRAM_FW_ME_CFG_BS->ME_MV_SORT_EN;
    pHW_ME_REG->me_me_curr_blk_ctrl_1.bits.ME_MV_CAND_NUM_UP =
        pNVRAM_FW_ME_CFG_BS->ME_MV_CAND_NUM_UP;
    pHW_ME_REG->me_me_curr_blk_ctrl_1.bits.ME_MV_MED_NZBLK_SEL =
        pNVRAM_FW_ME_CFG_BS->ME_MV_MED_NZBLK_SEL;
    pHW_ME_REG->me_me_curr_blk_ctrl_1.bits.ME_SAD2MVP_ANTINOISE_EN =
        pNVRAM_FW_ME_CFG_BS->ME_SAD2MVP_ANTINOISE_EN;
    pHW_ME_REG->me_me_curr_blk_ctrl_2.bits.ME_HARRIS_CORN_FORCE =
        pNVRAM_FW_ME_CFG_BS->ME_HARRIS_CORN_FORCE;
    pHW_ME_REG->me_me_curr_blk_ctrl_2.bits.ME_FORCE_HARRIS_RESP_VALUE =
        pNVRAM_FW_ME_CFG_BS->ME_FORCE_HARRIS_RESP_VALUE;
    pHW_ME_REG->me_me_curr_blk_ctrl_3.bits.ME_VARIANCE_FORCE =
        pNVRAM_FW_ME_CFG_BS->ME_VARIANCE_FORCE;
    pHW_ME_REG->me_me_curr_blk_ctrl_3.bits.ME_FORCE_VARIANCE_VALUE =
        pNVRAM_FW_ME_CFG_BS->ME_FORCE_VARIANCE_VALUE;
    pHW_ME_REG->me_me_curr_blk_ctrl_4.bits.ME_CORNER_LEVEL_FORCE =
        pNVRAM_FW_ME_CFG_BS->ME_CORNER_LEVEL_FORCE;
    pHW_ME_REG->me_me_curr_blk_ctrl_4.bits.ME_FORCE_CORNER_LEVEL_VALUE =
        pNVRAM_FW_ME_CFG_BS->ME_FORCE_CORNER_LEVEL_VALUE;
    pHW_ME_REG->me_me_curr_blk_ctrl_4.bits.ME_STILL_REGION_FORCE =
        pNVRAM_FW_ME_CFG_BS->ME_STILL_REGION_FORCE;
    pHW_ME_REG->me_me_curr_blk_ctrl_4.bits.ME_FORCE_STILRGN_FCTR_VALUE =
        pNVRAM_FW_ME_CFG_BS->ME_FORCE_STILRGN_FCTR_VALUE;
    pHW_ME_REG->me_me_curr_blk_cost_ctrl_1.bits.ME_COST_APL_THL_APPLY =
        pNVRAM_FW_ME_CFG_BS->ME_COST_APL_THL_APPLY;
    pHW_ME_REG->me_me_curr_blk_cost_ctrl_1.bits.ME_COST_APL_STP_APPLY =
        pNVRAM_FW_ME_CFG_BS->ME_COST_APL_STP_APPLY;
    pHW_ME_REG->me_me_curr_blk_cost_ctrl_1.bits.ME_COST_APL_THL_NAPPLY =
        pNVRAM_FW_ME_CFG_BS->ME_COST_APL_THL_NAPPLY;
    pHW_ME_REG->me_me_curr_blk_cost_ctrl_1.bits.ME_COST_APL_STP_NAPPLY =
        pNVRAM_FW_ME_CFG_BS->ME_COST_APL_STP_NAPPLY;
    pHW_ME_REG->me_me_curr_blk_cost_ctrl_2.bits.ME_COST_APL_APPLY_WT =
        pNVRAM_FW_ME_CFG_BS->ME_COST_APL_APPLY_WT;
    pHW_ME_REG->me_me_curr_blk_cost_ctrl_2.bits.ME_SAD_BLENDING_FORCE_MODE =
        pNVRAM_FW_ME_CFG_BS->ME_SAD_BLENDING_FORCE_MODE;
    pHW_ME_REG->me_me_curr_blk_cost_ctrl_2.bits.ME_SAD_BLENDING_FORCE_WT =
        pNVRAM_FW_ME_CFG_BS->ME_SAD_BLENDING_FORCE_WT;
    pHW_ME_REG->me_me_l0_rand_horz_lut_1.bits.ME_L0_RNDTBL_H1 =
        pNVRAM_FW_ME_CFG_BS->ME_L0_RNDTBL_H1;
    pHW_ME_REG->me_me_l0_rand_horz_lut_1.bits.ME_L0_RNDTBL_H2 =
        pNVRAM_FW_ME_CFG_BS->ME_L0_RNDTBL_H2;
    pHW_ME_REG->me_me_l0_rand_horz_lut_1.bits.ME_L0_RNDTBL_H3 =
        pNVRAM_FW_ME_CFG_BS->ME_L0_RNDTBL_H3;
    pHW_ME_REG->me_me_l0_rand_horz_lut_1.bits.ME_L0_RNDTBL_H4 =
        pNVRAM_FW_ME_CFG_BS->ME_L0_RNDTBL_H4;
    pHW_ME_REG->me_me_l0_rand_horz_lut_2.bits.ME_L0_RNDTBL_H5 =
        pNVRAM_FW_ME_CFG_BS->ME_L0_RNDTBL_H5;
    pHW_ME_REG->me_me_l0_rand_vert_lut_1.bits.ME_L0_RNDTBL_V1 =
        pNVRAM_FW_ME_CFG_BS->ME_L0_RNDTBL_V1;
    pHW_ME_REG->me_me_l0_rand_vert_lut_1.bits.ME_L0_RNDTBL_V2 =
        pNVRAM_FW_ME_CFG_BS->ME_L0_RNDTBL_V2;
    pHW_ME_REG->me_me_l0_rand_vert_lut_1.bits.ME_L0_RNDTBL_V3 =
        pNVRAM_FW_ME_CFG_BS->ME_L0_RNDTBL_V3;
    pHW_ME_REG->me_me_l0_rand_vert_lut_1.bits.ME_L0_RNDTBL_V4 =
        pNVRAM_FW_ME_CFG_BS->ME_L0_RNDTBL_V4;
    pHW_ME_REG->me_me_l0_rand_vert_lut_2.bits.ME_L0_RNDTBL_V5 =
        pNVRAM_FW_ME_CFG_BS->ME_L0_RNDTBL_V5;
    pHW_ME_REG->me_me_l0_prepare_mv_ctrl.bits.ME_L0_MV_AVGCAND_DIFF_TH =
        pNVRAM_FW_ME_CFG_BS->ME_L0_MV_AVGCAND_DIFF_TH;
    pHW_ME_REG->me_me_l0_prepare_mv_ctrl.bits.ME_L0_MV_RAND_X_GAIN =
        pNVRAM_FW_ME_CFG_BS->ME_L0_MV_RAND_X_GAIN;
    pHW_ME_REG->me_me_l0_prepare_mv_ctrl.bits.ME_L0_MV_RAND_Y_GAIN =
        pNVRAM_FW_ME_CFG_BS->ME_L0_MV_RAND_Y_GAIN;
    pHW_ME_REG->me_me_l1_rand_horz_lut_1.bits.ME_L1_RNDTBL_H1 =
        pNVRAM_FW_ME_CFG_BS->ME_L1_RNDTBL_H1;
    pHW_ME_REG->me_me_l1_rand_horz_lut_1.bits.ME_L1_RNDTBL_H2 =
        pNVRAM_FW_ME_CFG_BS->ME_L1_RNDTBL_H2;
    pHW_ME_REG->me_me_l1_rand_horz_lut_1.bits.ME_L1_RNDTBL_H3 =
        pNVRAM_FW_ME_CFG_BS->ME_L1_RNDTBL_H3;
    pHW_ME_REG->me_me_l1_rand_horz_lut_1.bits.ME_L1_RNDTBL_H4 =
        pNVRAM_FW_ME_CFG_BS->ME_L1_RNDTBL_H4;
    pHW_ME_REG->me_me_l1_rand_horz_lut_2.bits.ME_L1_RNDTBL_H5 =
        pNVRAM_FW_ME_CFG_BS->ME_L1_RNDTBL_H5;
    pHW_ME_REG->me_me_l1_rand_vert_lut_1.bits.ME_L1_RNDTBL_V1 =
        pNVRAM_FW_ME_CFG_BS->ME_L1_RNDTBL_V1;
    pHW_ME_REG->me_me_l1_rand_vert_lut_1.bits.ME_L1_RNDTBL_V2 =
        pNVRAM_FW_ME_CFG_BS->ME_L1_RNDTBL_V2;
    pHW_ME_REG->me_me_l1_rand_vert_lut_1.bits.ME_L1_RNDTBL_V3 =
        pNVRAM_FW_ME_CFG_BS->ME_L1_RNDTBL_V3;
    pHW_ME_REG->me_me_l1_rand_vert_lut_1.bits.ME_L1_RNDTBL_V4 =
        pNVRAM_FW_ME_CFG_BS->ME_L1_RNDTBL_V4;
    pHW_ME_REG->me_me_l1_rand_vert_lut_2.bits.ME_L1_RNDTBL_V5 =
        pNVRAM_FW_ME_CFG_BS->ME_L1_RNDTBL_V5;
    pHW_ME_REG->me_me_l0_histogram_mv_1.bits.ME_L0_PROP_TEXTURE_BLK_CENSUS_TH0 =
        pNVRAM_FW_ME_CFG_BS->ME_L0_PROP_TEXTURE_BLK_CENSUS_TH0;
    pHW_ME_REG->me_me_l0_histogram_mv_1.bits.ME_L0_PROP_TEXTURE_BLK_CENSUS_TH1 =
        pNVRAM_FW_ME_CFG_BS->ME_L0_PROP_TEXTURE_BLK_CENSUS_TH1;
    pHW_ME_REG->me_me_l0_histogram_mv_1.bits.ME_L0_PROP_TEXTURE_BLK_CENSUS_TH2 =
        pNVRAM_FW_ME_CFG_BS->ME_L0_PROP_TEXTURE_BLK_CENSUS_TH2;
    pHW_ME_REG->me_me_l0_histogram_mv_1.bits.ME_L0_PROP_TEXTURE_BLK_CENSUS_TH3 =
        pNVRAM_FW_ME_CFG_BS->ME_L0_PROP_TEXTURE_BLK_CENSUS_TH3;
    pHW_ME_REG->me_me_l0_histogram_mv_2.bits.ME_L0_PROP_TEXTURE_BLK_VAR_LEVEL =
        pNVRAM_FW_ME_CFG_BS->ME_L0_PROP_TEXTURE_BLK_VAR_LEVEL;
    pHW_ME_REG->me_me_l0_histogram_mv_2.bits.ME_L0_PROP_FLAT_BLK_VAR_LEVEL =
        pNVRAM_FW_ME_CFG_BS->ME_L0_PROP_FLAT_BLK_VAR_LEVEL;
    pHW_ME_REG->me_me_l0_histogram_mv_2.bits.ME_L0_PROP_HISTOGRAM_MV_MARGIN_X =
        pNVRAM_FW_ME_CFG_BS->ME_L0_PROP_HISTOGRAM_MV_MARGIN_X;
    pHW_ME_REG->me_me_l0_histogram_mv_2.bits.ME_L0_PROP_HISTOGRAM_MV_MARGIN_Y =
        pNVRAM_FW_ME_CFG_BS->ME_L0_PROP_HISTOGRAM_MV_MARGIN_Y;
    pHW_ME_REG->me_me_l0_histogram_mv_2.bits.ME_L0_PROP_CONSTANT_PNLTY =
        pNVRAM_FW_ME_CFG_BS->ME_L0_PROP_CONSTANT_PNLTY;
    pHW_ME_REG->me_me_l0_histogram_mv_2.bits.ME_L0_PROP_MV_PNLTY_LEVEL_SCALE =
        pNVRAM_FW_ME_CFG_BS->ME_L0_PROP_MV_PNLTY_LEVEL_SCALE;
    pHW_ME_REG->me_me_l0_histogram_mv_3.bits.ME_L0_PROP_MV_PNLTY_SCALE0 =
        pNVRAM_FW_ME_CFG_BS->ME_L0_PROP_MV_PNLTY_SCALE0;
    pHW_ME_REG->me_me_l0_histogram_mv_3.bits.ME_L0_PROP_MV_PNLTY_SCALE1 =
        pNVRAM_FW_ME_CFG_BS->ME_L0_PROP_MV_PNLTY_SCALE1;
    pHW_ME_REG->me_me_l0_histogram_mv_3.bits.ME_L0_PROP_MV_PNLTY_SCALE2 =
        pNVRAM_FW_ME_CFG_BS->ME_L0_PROP_MV_PNLTY_SCALE2;
    pHW_ME_REG->me_me_l0_histogram_mv_3.bits.ME_L0_PROP_MV_PNLTY_SCALE3 =
        pNVRAM_FW_ME_CFG_BS->ME_L0_PROP_MV_PNLTY_SCALE3;
    pHW_ME_REG->me_me_l0_histogram_mv_4.bits.ME_L0_PROP_MV_PNLTY_SCALE4 =
        pNVRAM_FW_ME_CFG_BS->ME_L0_PROP_MV_PNLTY_SCALE4;
    pHW_ME_REG->me_me_l0_histogram_mv_4.bits.ME_L0_PROP_MV_PNLTY_SCALE5 =
        pNVRAM_FW_ME_CFG_BS->ME_L0_PROP_MV_PNLTY_SCALE5;
    pHW_ME_REG->me_me_l0_histogram_mv_4.bits.ME_L0_PROP_MV_PNLTY_SCALE6 =
        pNVRAM_FW_ME_CFG_BS->ME_L0_PROP_MV_PNLTY_SCALE6;
    pHW_ME_REG->me_me_l0_histogram_mv_4.bits.ME_L0_PROP_MV_PNLTY_SCALE7 =
        pNVRAM_FW_ME_CFG_BS->ME_L0_PROP_MV_PNLTY_SCALE7;
    pHW_ME_REG->me_me_l1_histogram_mv_1.bits.ME_L1_PROP_TEXTURE_BLK_CENSUS_TH0 =
        pNVRAM_FW_ME_CFG_BS->ME_L1_PROP_TEXTURE_BLK_CENSUS_TH0;
    pHW_ME_REG->me_me_l1_histogram_mv_1.bits.ME_L1_PROP_TEXTURE_BLK_CENSUS_TH1 =
        pNVRAM_FW_ME_CFG_BS->ME_L1_PROP_TEXTURE_BLK_CENSUS_TH1;
    pHW_ME_REG->me_me_l1_histogram_mv_1.bits.ME_L1_PROP_TEXTURE_BLK_CENSUS_TH2 =
        pNVRAM_FW_ME_CFG_BS->ME_L1_PROP_TEXTURE_BLK_CENSUS_TH2;
    pHW_ME_REG->me_me_l1_histogram_mv_1.bits.ME_L1_PROP_TEXTURE_BLK_CENSUS_TH3 =
        pNVRAM_FW_ME_CFG_BS->ME_L1_PROP_TEXTURE_BLK_CENSUS_TH3;
    pHW_ME_REG->me_me_l1_histogram_mv_2.bits.ME_L1_PROP_TEXTURE_BLK_VAR_LEVEL =
        pNVRAM_FW_ME_CFG_BS->ME_L1_PROP_TEXTURE_BLK_VAR_LEVEL;
    pHW_ME_REG->me_me_l1_histogram_mv_2.bits.ME_L1_PROP_FLAT_BLK_VAR_LEVEL =
        pNVRAM_FW_ME_CFG_BS->ME_L1_PROP_FLAT_BLK_VAR_LEVEL;
    pHW_ME_REG->me_me_l1_histogram_mv_2.bits.ME_L1_PROP_HISTOGRAM_MV_MARGIN_X =
        pNVRAM_FW_ME_CFG_BS->ME_L1_PROP_HISTOGRAM_MV_MARGIN_X;
    pHW_ME_REG->me_me_l1_histogram_mv_2.bits.ME_L1_PROP_HISTOGRAM_MV_MARGIN_Y =
        pNVRAM_FW_ME_CFG_BS->ME_L1_PROP_HISTOGRAM_MV_MARGIN_Y;
    pHW_ME_REG->me_me_l1_histogram_mv_2.bits.ME_L1_PROP_CONSTANT_PNLTY =
        pNVRAM_FW_ME_CFG_BS->ME_L1_PROP_CONSTANT_PNLTY;
    pHW_ME_REG->me_me_l1_histogram_mv_2.bits.ME_L1_PROP_MV_PNLTY_LEVEL_SCALE =
        pNVRAM_FW_ME_CFG_BS->ME_L1_PROP_MV_PNLTY_LEVEL_SCALE;
    pHW_ME_REG->me_me_l1_histogram_mv_3.bits.ME_L1_PROP_MV_PNLTY_SCALE0 =
        pNVRAM_FW_ME_CFG_BS->ME_L1_PROP_MV_PNLTY_SCALE0;
    pHW_ME_REG->me_me_l1_histogram_mv_3.bits.ME_L1_PROP_MV_PNLTY_SCALE1 =
        pNVRAM_FW_ME_CFG_BS->ME_L1_PROP_MV_PNLTY_SCALE1;
    pHW_ME_REG->me_me_l1_histogram_mv_3.bits.ME_L1_PROP_MV_PNLTY_SCALE2 =
        pNVRAM_FW_ME_CFG_BS->ME_L1_PROP_MV_PNLTY_SCALE2;
    pHW_ME_REG->me_me_l1_histogram_mv_3.bits.ME_L1_PROP_MV_PNLTY_SCALE3 =
        pNVRAM_FW_ME_CFG_BS->ME_L1_PROP_MV_PNLTY_SCALE3;
    pHW_ME_REG->me_me_l1_histogram_mv_4.bits.ME_L1_PROP_MV_PNLTY_SCALE4 =
        pNVRAM_FW_ME_CFG_BS->ME_L1_PROP_MV_PNLTY_SCALE4;
    pHW_ME_REG->me_me_l1_histogram_mv_4.bits.ME_L1_PROP_MV_PNLTY_SCALE5 =
        pNVRAM_FW_ME_CFG_BS->ME_L1_PROP_MV_PNLTY_SCALE5;
    pHW_ME_REG->me_me_l1_histogram_mv_4.bits.ME_L1_PROP_MV_PNLTY_SCALE6 =
        pNVRAM_FW_ME_CFG_BS->ME_L1_PROP_MV_PNLTY_SCALE6;
    pHW_ME_REG->me_me_l1_histogram_mv_4.bits.ME_L1_PROP_MV_PNLTY_SCALE7 =
        pNVRAM_FW_ME_CFG_BS->ME_L1_PROP_MV_PNLTY_SCALE7;
    pHW_ME_REG->me_me_histogram_mv_1.bits.ME_PROP_MAX_S0_TEMP_WEIGHT =
        pNVRAM_FW_ME_CFG_BS->ME_PROP_MAX_S0_TEMP_WEIGHT;
    pHW_ME_REG->me_me_histogram_mv_1.bits.ME_PROP_MAX_TEMP_WEIGHT =
        pNVRAM_FW_ME_CFG_BS->ME_PROP_MAX_TEMP_WEIGHT;
    pHW_ME_REG->me_me_histogram_mv_1.bits.ME_PROP_MAX_SPAT_WEIGHT =
        pNVRAM_FW_ME_CFG_BS->ME_PROP_MAX_SPAT_WEIGHT;
    pHW_ME_REG->me_me_histogram_mv_1.bits.ME_HIER_WEIGHT =
        pNVRAM_FW_ME_CFG_BS->ME_HIER_WEIGHT;
    pHW_ME_REG->me_me_histogram_mv_1.bits.ME_ASSIST_WEIGHT =
        pNVRAM_FW_ME_CFG_BS->ME_ASSIST_WEIGHT;
    pHW_ME_REG->me_me_histogram_mv_1.bits.ME_TEMP_WEIGHT =
        pNVRAM_FW_ME_CFG_BS->ME_TEMP_WEIGHT;
    pHW_ME_REG->me_me_histogram_mv_1.bits.ME_S0_TEMP_WEIGHT =
        pNVRAM_FW_ME_CFG_BS->ME_S0_TEMP_WEIGHT;
    pHW_ME_REG->me_me_histogram_mv_1.bits.ME_NON_PROP_SPAT_WEIGHT =
        pNVRAM_FW_ME_CFG_BS->ME_NON_PROP_SPAT_WEIGHT;
    pHW_ME_REG->me_me_histogram_mv_2.bits.ME_FLAT_BLK_SPAT_WEIGHT1 =
        pNVRAM_FW_ME_CFG_BS->ME_FLAT_BLK_SPAT_WEIGHT1;
    pHW_ME_REG->me_me_histogram_mv_2.bits.ME_FLAT_BLK_SPAT_WEIGHT2 =
        pNVRAM_FW_ME_CFG_BS->ME_FLAT_BLK_SPAT_WEIGHT2;
    pHW_ME_REG->me_me_histogram_mv_2.bits.ME_FLAT_BLK_SPAT_WEIGHT3 =
        pNVRAM_FW_ME_CFG_BS->ME_FLAT_BLK_SPAT_WEIGHT3;
    pHW_ME_REG->me_me_histogram_mv_2.bits.ME_FLAT_BLK_SPAT_WEIGHT4 =
        pNVRAM_FW_ME_CFG_BS->ME_FLAT_BLK_SPAT_WEIGHT4;
    pHW_ME_REG->me_me_histogram_mv_2.bits.ME_TEXTURE_BLK_SPAT_WEIGHT1 =
        pNVRAM_FW_ME_CFG_BS->ME_TEXTURE_BLK_SPAT_WEIGHT1;
    pHW_ME_REG->me_me_histogram_mv_2.bits.ME_TEXTURE_BLK_SPAT_WEIGHT2 =
        pNVRAM_FW_ME_CFG_BS->ME_TEXTURE_BLK_SPAT_WEIGHT2;
    pHW_ME_REG->me_me_histogram_mv_2.bits.ME_TEXTURE_BLK_SPAT_WEIGHT3 =
        pNVRAM_FW_ME_CFG_BS->ME_TEXTURE_BLK_SPAT_WEIGHT3;
    pHW_ME_REG->me_me_histogram_mv_2.bits.ME_TEXTURE_BLK_SPAT_WEIGHT4 =
        pNVRAM_FW_ME_CFG_BS->ME_TEXTURE_BLK_SPAT_WEIGHT4;
    pHW_ME_REG->me_me_histogram_mv_3.bits.ME_PROP_MV_PNLTY_WEIGHT_TH0 =
        pNVRAM_FW_ME_CFG_BS->ME_PROP_MV_PNLTY_WEIGHT_TH0;
    pHW_ME_REG->me_me_histogram_mv_3.bits.ME_PROP_MV_PNLTY_WEIGHT_TH1 =
        pNVRAM_FW_ME_CFG_BS->ME_PROP_MV_PNLTY_WEIGHT_TH1;
    pHW_ME_REG->me_me_histogram_mv_3.bits.ME_PROP_MV_PNLTY_WEIGHT_TH2 =
        pNVRAM_FW_ME_CFG_BS->ME_PROP_MV_PNLTY_WEIGHT_TH2;
    pHW_ME_REG->me_me_histogram_mv_3.bits.ME_PROP_MV_PNLTY_WEIGHT_TH3 =
        pNVRAM_FW_ME_CFG_BS->ME_PROP_MV_PNLTY_WEIGHT_TH3;
    pHW_ME_REG->me_me_histogram_mv_3.bits.ME_PROP_MV_PNLTY_WEIGHT_TH4 =
        pNVRAM_FW_ME_CFG_BS->ME_PROP_MV_PNLTY_WEIGHT_TH4;
    pHW_ME_REG->me_me_histogram_mv_3.bits.ME_PROP_MV_PNLTY_WEIGHT_TH5 =
        pNVRAM_FW_ME_CFG_BS->ME_PROP_MV_PNLTY_WEIGHT_TH5;
    pHW_ME_REG->me_me_histogram_mv_3.bits.ME_PROP_MV_PNLTY_WEIGHT_TH6 =
        pNVRAM_FW_ME_CFG_BS->ME_PROP_MV_PNLTY_WEIGHT_TH6;
    pHW_ME_REG->me_me_histogram_mv_3.bits.ME_PROP_MV_PNLTY_WEIGHT_TH7 =
        pNVRAM_FW_ME_CFG_BS->ME_PROP_MV_PNLTY_WEIGHT_TH7;
    pHW_ME_REG->me_me_histogram_mv_4.bits.ME_PROP_WEIGHT_NORMALIZE =
        pNVRAM_FW_ME_CFG_BS->ME_PROP_WEIGHT_NORMALIZE;
    pHW_ME_REG->me_me_histogram_mv_4.bits.ME_PROP_HIER_CAND_USED =
        pNVRAM_FW_ME_CFG_BS->ME_PROP_HIER_CAND_USED;
    pHW_ME_REG->me_me_histogram_mv_4.bits.ME_TEMP_WEIGHT_ADJUST_HIER =
        pNVRAM_FW_ME_CFG_BS->ME_TEMP_WEIGHT_ADJUST_HIER;
    pHW_ME_REG->me_me_histogram_mv_4.bits.ME_SPAT_WEIGHT_ADJUST_HIER =
        pNVRAM_FW_ME_CFG_BS->ME_SPAT_WEIGHT_ADJUST_HIER;
    pHW_ME_REG->me_me_histogram_mv_4.bits.ME_ADDITIONAL_WEIGHT_HIER =
        pNVRAM_FW_ME_CFG_BS->ME_ADDITIONAL_WEIGHT_HIER;
    pHW_ME_REG->me_me_histogram_mv_4.bits.ME_PROP_HIER_CAND_MARGIN_X =
        pNVRAM_FW_ME_CFG_BS->ME_PROP_HIER_CAND_MARGIN_X;
    pHW_ME_REG->me_me_histogram_mv_4.bits.ME_PROP_HIER_CAND_MARGIN_Y =
        pNVRAM_FW_ME_CFG_BS->ME_PROP_HIER_CAND_MARGIN_Y;
    pHW_ME_REG->me_me_histogram_mv_4.bits.ME_PROP_NUM_HISTO_MV_USED =
        pNVRAM_FW_ME_CFG_BS->ME_PROP_NUM_HISTO_MV_USED;
    pHW_ME_REG->me_me_histogram_mv_5.bits.ME_PROP_ASSIST_CAND_USED =
        pNVRAM_FW_ME_CFG_BS->ME_PROP_ASSIST_CAND_USED;
    pHW_ME_REG->me_me_histogram_mv_5.bits.ME_TEMP_WEIGHT_ADJUST_MMG =
        pNVRAM_FW_ME_CFG_BS->ME_TEMP_WEIGHT_ADJUST_MMG;
    pHW_ME_REG->me_me_histogram_mv_5.bits.ME_SPAT_WEIGHT_ADJUST_MMG =
        pNVRAM_FW_ME_CFG_BS->ME_SPAT_WEIGHT_ADJUST_MMG;
    pHW_ME_REG->me_me_histogram_mv_5.bits.ME_ADDITIONAL_WEIGHT_MMG =
        pNVRAM_FW_ME_CFG_BS->ME_ADDITIONAL_WEIGHT_MMG;
    pHW_ME_REG->me_me_histogram_mv_5.bits.ME_ADDITIONAL_WEIGHT_SCALE1_MMG =
        pNVRAM_FW_ME_CFG_BS->ME_ADDITIONAL_WEIGHT_SCALE1_MMG;
    pHW_ME_REG->me_me_histogram_mv_5.bits.ME_ADDITIONAL_WEIGHT_SCALE2_MMG =
        pNVRAM_FW_ME_CFG_BS->ME_ADDITIONAL_WEIGHT_SCALE2_MMG;
    pHW_ME_REG->me_me_histogram_mv_5.bits.ME_ADDITIONAL_WEIGHT_SCALE3_MMG =
        pNVRAM_FW_ME_CFG_BS->ME_ADDITIONAL_WEIGHT_SCALE3_MMG;
    pHW_ME_REG->me_me_histogram_mv_5.bits.ME_HISTOGRAM_MV_EN =
        pNVRAM_FW_ME_CFG_BS->ME_HISTOGRAM_MV_EN;
    pHW_ME_REG->me_me_histogram_mv_6.bits.ME_PROP_MMG_DISTANCE_MARGIN =
        pNVRAM_FW_ME_CFG_BS->ME_PROP_MMG_DISTANCE_MARGIN;
    pHW_ME_REG->me_me_histogram_mv_6.bits.ME_PROP_DISTANCE_SCALE1_MMG =
        pNVRAM_FW_ME_CFG_BS->ME_PROP_DISTANCE_SCALE1_MMG;
    pHW_ME_REG->me_me_histogram_mv_6.bits.ME_PROP_DISTANCE_SCALE2_MMG =
        pNVRAM_FW_ME_CFG_BS->ME_PROP_DISTANCE_SCALE2_MMG;
    pHW_ME_REG->me_me_histogram_mv_6.bits.ME_PROP_DISTANCE_SCALE3_MMG =
        pNVRAM_FW_ME_CFG_BS->ME_PROP_DISTANCE_SCALE3_MMG;
    pHW_ME_REG->me_me_frm_stat_ctrl.bits.ME_L0_SAD_SUM_DENOISE_EN =
        pNVRAM_FW_ME_CFG_BS->ME_L0_SAD_SUM_DENOISE_EN;
    pHW_ME_REG->me_me_frm_stat_ctrl.bits.ME_L0_AC_SAD_SUM_DENOISE_EN =
        pNVRAM_FW_ME_CFG_BS->ME_L0_AC_SAD_SUM_DENOISE_EN;
    pHW_ME_REG->me_me_frm_stat_ctrl.bits.ME_L1_SAD_SUM_DENOISE_EN =
        pNVRAM_FW_ME_CFG_BS->ME_L1_SAD_SUM_DENOISE_EN;
    pHW_ME_REG->me_me_frm_stat_ctrl.bits.ME_L1_AC_SAD_SUM_DENOISE_EN =
        pNVRAM_FW_ME_CFG_BS->ME_L1_AC_SAD_SUM_DENOISE_EN;
}

void fw_me_update_me_mode0(
    ISP_HW_ME_T* pHW_ME_REG,
    FW_ME_FST* pFWME_FST,
    const isp_fwme_Param* const pNVRAM_FW_ME,
    const isp_fwmecfgbi_Param* const pNVRAM_FW_ME_CFG_BI,
    const isp_fwmecfgbs_Param* const pNVRAM_FW_ME_CFG_BS,
    const MUINT32* const pHWME_FST_T_minus2_mode0,
    const MUINT32* const pHWME_FST_T_minus2_mode1,
    const FB_FST* const pMMG_FBFST,
    const FW_ME_FST* const pFWME_FST_T_minus1,
    const FW_ME_TCY_FST_T* const pTCY_FST,
    const WPE_FST* const pWPE_FST) {
  FW_ME_FST* pfw_me_fst = reinterpret_cast<FW_ME_FST*>(pFWME_FST);
  fw_me_core(pNVRAM_FW_ME, pHWME_FST_T_minus2_mode0, pHWME_FST_T_minus2_mode1,
             pMMG_FBFST, pFWME_FST_T_minus1, pFWME_FST, pWPE_FST);

  fw_me_update_me_mode0_part1(pHW_ME_REG, pNVRAM_FW_ME_CFG_BI);
  fw_me_update_me_mode0_part2(pHW_ME_REG, pNVRAM_FW_ME_CFG_BI);




  int match_sad_thd = 0;
  switch (pfw_me_fst->mmg_match_sad_lvl) {
    case 0:
      match_sad_thd =
          pNVRAM_FW_ME_CFG_BI->ME_MMG_MATCH_SAD_THD_LV0;
      break;
    case 1:
      match_sad_thd =
          pNVRAM_FW_ME_CFG_BI->ME_MMG_MATCH_SAD_THD_LV1;
      break;
    case 2:
      match_sad_thd =
          pNVRAM_FW_ME_CFG_BI->ME_MMG_MATCH_SAD_THD_LV2;
      break;
    case 3:
      match_sad_thd =
          pNVRAM_FW_ME_CFG_BI->ME_MMG_MATCH_SAD_THD_LV3;
      break;
    case 4:
      match_sad_thd =
          pNVRAM_FW_ME_CFG_BI->ME_MMG_MATCH_SAD_THD_LV4;
      break;
    case 5:
      match_sad_thd =
          pNVRAM_FW_ME_CFG_BI->ME_MMG_MATCH_SAD_THD_LV5;
      break;
    case 6:
      match_sad_thd =
          pNVRAM_FW_ME_CFG_BI->ME_MMG_MATCH_SAD_THD_LV6;
      break;
    case 7:
      match_sad_thd =
          pNVRAM_FW_ME_CFG_BI->ME_MMG_MATCH_SAD_THD_LV7;
      break;
    case 8:
      match_sad_thd =
          pNVRAM_FW_ME_CFG_BI->ME_MMG_MATCH_SAD_THD_LV8;
      break;
    case 9:
      match_sad_thd =
          pNVRAM_FW_ME_CFG_BI->ME_MMG_MATCH_SAD_THD_LV9;
      break;
    case 10:
      match_sad_thd =
          pNVRAM_FW_ME_CFG_BI->ME_MMG_MATCH_SAD_THD_LV10;
      break;
    case 11:
      match_sad_thd =
          pNVRAM_FW_ME_CFG_BI->ME_MMG_MATCH_SAD_THD_LV11;
      break;
    case 12:
      match_sad_thd =
          pNVRAM_FW_ME_CFG_BI->ME_MMG_MATCH_SAD_THD_LV12;
      break;
    default:
      match_sad_thd =
          pNVRAM_FW_ME_CFG_BI->ME_MMG_MATCH_SAD_THD_LV13;
      break;
  }
  pHW_ME_REG->me_me_mmg_param2.bits.ME_MMG_MATCH_SAD_THD = match_sad_thd;

  int tcy_strength =
    pTCY_FST == NULL
    ? (50 * 20)
    : (static_cast<int>(pTCY_FST->output_tcy_str.strength.TCY_STR_LV_0) *
    static_cast<int>(pTCY_FST->output_tcy_str.strength.TCY_STR_LV_1));
  update_tcy_dep_reg(pHW_ME_REG, pNVRAM_FW_ME_CFG_BS, tcy_strength);

  if (pfw_me_fst->fb_lvl == 2) {
    pHW_ME_REG->me_conf_mv.bits.ME_CONF_MV_MAX =
        pNVRAM_FW_ME_CFG_BS->ME_CONF_MMGMV_MV_MAX;
    pHW_ME_REG->me_conf_sad.bits.ME_CONF_SAD_MAX =
        pNVRAM_FW_ME_CFG_BS->ME_CONF_MMGMV_SAD_MAX;
    pHW_ME_REG->me_conf_mv_blk_edge_1.bits.ME_CONF_MV_BLK_EDGE_MAX =
        pNVRAM_FW_ME_CFG_BS->ME_CONF_MMGMV_MV_BLK_EDGE_MAX;
    pHW_ME_REG->me_conf_mv_fil.bits.ME_CONF_MV_FIL_MAX =
        pNVRAM_FW_ME_CFG_BS->ME_CONF_MMGMV_MV_FIL_MAX;
    pHW_ME_REG->me_me_gmm_param0.bits.ME_GMM_TRANSLATION_BLEND_EN =
        pNVRAM_FW_ME_CFG_BS->ME_GMM_MMGMV_TRANSLATION_BLEND_EN;
    pHW_ME_REG->me_me_gmm_param0.bits.ME_GMM_EN =
        pNVRAM_FW_ME_CFG_BS->ME_GMM_MMGMV_EN;
    pHW_ME_REG->me_me_gmm_param1.bits.ME_GMM_TRANSLATION_MVX =
        pNVRAM_FW_ME_CFG_BS->ME_GMM_MMGMV_TRANSLATION_MVX;
    pHW_ME_REG->me_me_gmm_param1.bits.ME_GMM_TRANSLATION_MVY =
        pNVRAM_FW_ME_CFG_BS->ME_GMM_MMGMV_TRANSLATION_MVY;
    pHW_ME_REG->me_me_gmm_param2.bits.ME_GMM_TRANSLATION_BLEND_WEIGHT =
        pNVRAM_FW_ME_CFG_BS->ME_GMM_MMGMV_TRANSLATION_BLEND_WEIGHT;
    pHW_ME_REG->me_me_gmm_param2.bits.ME_GMM_BLENDING_WEIGHT =
        pNVRAM_FW_ME_CFG_BS->ME_GMM_MMGMV_BLENDING_WEIGHT;
  } else if (pfw_me_fst->fb_lvl == 1) {
    pHW_ME_REG->me_conf_mv.bits.ME_CONF_MV_MAX =
        pNVRAM_FW_ME_CFG_BS->ME_CONF_FORCE0_MV_MAX;
    pHW_ME_REG->me_conf_sad.bits.ME_CONF_SAD_MAX =
        pNVRAM_FW_ME_CFG_BS->ME_CONF_FORCE0_SAD_MAX;
    pHW_ME_REG->me_conf_mv_blk_edge_1.bits.ME_CONF_MV_BLK_EDGE_MAX =
        pNVRAM_FW_ME_CFG_BS->ME_CONF_FORCE0_MV_BLK_EDGE_MAX;
    pHW_ME_REG->me_conf_mv_fil.bits.ME_CONF_MV_FIL_MAX =
        pNVRAM_FW_ME_CFG_BS->ME_CONF_FORCE0_MV_FIL_MAX;
    pHW_ME_REG->me_me_gmm_param0.bits.ME_GMM_TRANSLATION_BLEND_EN =
        pNVRAM_FW_ME_CFG_BS->ME_GMM_FORCE0_TRANSLATION_BLEND_EN;
    pHW_ME_REG->me_me_gmm_param0.bits.ME_GMM_EN =
        pNVRAM_FW_ME_CFG_BS->ME_GMM_FORCE0_EN;
    pHW_ME_REG->me_me_gmm_param1.bits.ME_GMM_TRANSLATION_MVX =
        pNVRAM_FW_ME_CFG_BS->ME_GMM_FORCE0_TRANSLATION_MVX;
    pHW_ME_REG->me_me_gmm_param1.bits.ME_GMM_TRANSLATION_MVY =
        pNVRAM_FW_ME_CFG_BS->ME_GMM_FORCE0_TRANSLATION_MVY;
    pHW_ME_REG->me_me_gmm_param2.bits.ME_GMM_TRANSLATION_BLEND_WEIGHT =
        pNVRAM_FW_ME_CFG_BS->ME_GMM_FORCE0_TRANSLATION_BLEND_WEIGHT;
    pHW_ME_REG->me_me_gmm_param2.bits.ME_GMM_BLENDING_WEIGHT =
        pNVRAM_FW_ME_CFG_BS->ME_GMM_FORCE0_BLENDING_WEIGHT;
  } else {
    pHW_ME_REG->me_conf_mv.bits.ME_CONF_MV_MAX =
        pNVRAM_FW_ME_CFG_BS->ME_CONF_NORMAL_MV_MAX;
    pHW_ME_REG->me_conf_sad.bits.ME_CONF_SAD_MAX =
        pNVRAM_FW_ME_CFG_BS->ME_CONF_NORMAL_SAD_MAX;
    pHW_ME_REG->me_conf_mv_blk_edge_1.bits.ME_CONF_MV_BLK_EDGE_MAX =
        pNVRAM_FW_ME_CFG_BS->ME_CONF_NORMAL_MV_BLK_EDGE_MAX;
    pHW_ME_REG->me_conf_mv_fil.bits.ME_CONF_MV_FIL_MAX =
        pNVRAM_FW_ME_CFG_BS->ME_CONF_NORMAL_MV_FIL_MAX;
    pHW_ME_REG->me_me_gmm_param0.bits.ME_GMM_TRANSLATION_BLEND_EN =
        pNVRAM_FW_ME_CFG_BS->ME_GMM_NORMAL_TRANSLATION_BLEND_EN;
    pHW_ME_REG->me_me_gmm_param0.bits.ME_GMM_EN =
        pNVRAM_FW_ME_CFG_BS->ME_GMM_NORMAL_EN;
    pHW_ME_REG->me_me_gmm_param1.bits.ME_GMM_TRANSLATION_MVX =
        pNVRAM_FW_ME_CFG_BS->ME_GMM_NORMAL_TRANSLATION_MVX;
    pHW_ME_REG->me_me_gmm_param1.bits.ME_GMM_TRANSLATION_MVY =
        pNVRAM_FW_ME_CFG_BS->ME_GMM_NORMAL_TRANSLATION_MVY;
    pHW_ME_REG->me_me_gmm_param2.bits.ME_GMM_TRANSLATION_BLEND_WEIGHT =
        pNVRAM_FW_ME_CFG_BS->ME_GMM_NORMAL_TRANSLATION_BLEND_WEIGHT;
    pHW_ME_REG->me_me_gmm_param2.bits.ME_GMM_BLENDING_WEIGHT =
        pNVRAM_FW_ME_CFG_BS->ME_GMM_NORMAL_BLENDING_WEIGHT;
  }
  if ((pNVRAM_FW_ME->FB_GMM_MAPPING_EN) &&
      (pfw_me_fst->fb_mode != 0)) {
    pHW_ME_REG->me_me_gmm_param2.bits.ME_GMM_BLENDING_WEIGHT =
        pfw_me_fst->me_gmm_lvl;
    if (pfw_me_fst->fb_mode == 1)
      pHW_ME_REG->me_me_gmm_param2.bits.ME_GMM_TRANSLATION_BLEND_WEIGHT = 256;
    else if (pfw_me_fst->fb_mode == 2)
      pHW_ME_REG->me_me_gmm_param2.bits.ME_GMM_TRANSLATION_BLEND_WEIGHT = 0;
    else
      pHW_ME_REG->me_me_gmm_param2.bits.ME_GMM_TRANSLATION_BLEND_WEIGHT = 0;
  }

  fw_me_update_me_mode0_part3(pHW_ME_REG, pNVRAM_FW_ME_CFG_BS);

  if (pTCY_FST == NULL) {
    pHW_ME_REG->me_me_tcy_slope_ctrl1.bits.ME_TCY_SLOPE_0 = 32;
    pHW_ME_REG->me_me_tcy_slope_ctrl1.bits.ME_TCY_SLOPE_1 = 32;
    pHW_ME_REG->me_me_tcy_slope_ctrl1.bits.ME_TCY_SLOPE_2 = 32;
    pHW_ME_REG->me_me_tcy_slope_ctrl1.bits.ME_TCY_SLOPE_3 = 32;
    pHW_ME_REG->me_me_tcy_slope_ctrl2.bits.ME_TCY_SLOPE_4 = 32;
    pHW_ME_REG->me_me_tcy_slope_ctrl2.bits.ME_TCY_SLOPE_5 = 32;
    pHW_ME_REG->me_me_tcy_slope_ctrl2.bits.ME_TCY_SLOPE_6 = 32;
    pHW_ME_REG->me_me_tcy_slope_ctrl2.bits.ME_TCY_SLOPE_7 = 32;
    pHW_ME_REG->me_me_tcy_slope_ctrl3.bits.ME_TCY_SLOPE_8 = 32;
    pHW_ME_REG->me_me_tcy_slope_ctrl3.bits.ME_TCY_SLOPE_9 = 32;
    pHW_ME_REG->me_me_tcy_slope_ctrl3.bits.ME_TCY_SLOPE_A = 32;
    pHW_ME_REG->me_me_tcy_slope_ctrl3.bits.ME_TCY_SLOPE_B = 32;
    pHW_ME_REG->me_me_tcy_slope_ctrl4.bits.ME_TCY_SLOPE_C = 32;
    pHW_ME_REG->me_me_tcy_slope_ctrl4.bits.ME_TCY_SLOPE_D = 32;
    pHW_ME_REG->me_me_tcy_slope_ctrl4.bits.ME_TCY_SLOPE_E = 32;
    pHW_ME_REG->me_me_tcy_slope_ctrl4.bits.ME_TCY_SLOPE_F = 32;
  } else {
    pHW_ME_REG->me_me_tcy_slope_ctrl1.bits.ME_TCY_SLOPE_0 =
        static_cast<int>(pTCY_FST->output_tcy_slope.slope.TCY_SLOPE_0.SLOPE_0);
    pHW_ME_REG->me_me_tcy_slope_ctrl1.bits.ME_TCY_SLOPE_1 =
        static_cast<int>(pTCY_FST->output_tcy_slope.slope.TCY_SLOPE_0.SLOPE_1);
    pHW_ME_REG->me_me_tcy_slope_ctrl1.bits.ME_TCY_SLOPE_2 =
        static_cast<int>(pTCY_FST->output_tcy_slope.slope.TCY_SLOPE_0.SLOPE_2);
    pHW_ME_REG->me_me_tcy_slope_ctrl1.bits.ME_TCY_SLOPE_3 =
        static_cast<int>(pTCY_FST->output_tcy_slope.slope.TCY_SLOPE_0.SLOPE_3);
    pHW_ME_REG->me_me_tcy_slope_ctrl2.bits.ME_TCY_SLOPE_4 =
        static_cast<int>(pTCY_FST->output_tcy_slope.slope.TCY_SLOPE_4.SLOPE_4);
    pHW_ME_REG->me_me_tcy_slope_ctrl2.bits.ME_TCY_SLOPE_5 =
        static_cast<int>(pTCY_FST->output_tcy_slope.slope.TCY_SLOPE_4.SLOPE_5);
    pHW_ME_REG->me_me_tcy_slope_ctrl2.bits.ME_TCY_SLOPE_6 =
        static_cast<int>(pTCY_FST->output_tcy_slope.slope.TCY_SLOPE_4.SLOPE_6);
    pHW_ME_REG->me_me_tcy_slope_ctrl2.bits.ME_TCY_SLOPE_7 =
        static_cast<int>(pTCY_FST->output_tcy_slope.slope.TCY_SLOPE_4.SLOPE_7);
    pHW_ME_REG->me_me_tcy_slope_ctrl3.bits.ME_TCY_SLOPE_8 =
        static_cast<int>(pTCY_FST->output_tcy_slope.slope.TCY_SLOPE_8.SLOPE_8);
    pHW_ME_REG->me_me_tcy_slope_ctrl3.bits.ME_TCY_SLOPE_9 =
        static_cast<int>(pTCY_FST->output_tcy_slope.slope.TCY_SLOPE_8.SLOPE_9);
    pHW_ME_REG->me_me_tcy_slope_ctrl3.bits.ME_TCY_SLOPE_A =
        static_cast<int>(pTCY_FST->output_tcy_slope.slope.TCY_SLOPE_8.SLOPE_A);
    pHW_ME_REG->me_me_tcy_slope_ctrl3.bits.ME_TCY_SLOPE_B =
        static_cast<int>(pTCY_FST->output_tcy_slope.slope.TCY_SLOPE_8.SLOPE_B);
    pHW_ME_REG->me_me_tcy_slope_ctrl4.bits.ME_TCY_SLOPE_C =
        static_cast<int>(pTCY_FST->output_tcy_slope.slope.TCY_SLOPE_C.SLOPE_C);
    pHW_ME_REG->me_me_tcy_slope_ctrl4.bits.ME_TCY_SLOPE_D =
        static_cast<int>(pTCY_FST->output_tcy_slope.slope.TCY_SLOPE_C.SLOPE_D);
    pHW_ME_REG->me_me_tcy_slope_ctrl4.bits.ME_TCY_SLOPE_E =
        static_cast<int>(pTCY_FST->output_tcy_slope.slope.TCY_SLOPE_C.SLOPE_E);
    pHW_ME_REG->me_me_tcy_slope_ctrl4.bits.ME_TCY_SLOPE_F =
        static_cast<int>(pTCY_FST->output_tcy_slope.slope.TCY_SLOPE_C.SLOPE_F);
  }

  pHW_ME_REG->me_me_l0_denoise_ctrl5.bits.ME_L0_BLK_DENOISE_SAD_TCY_GAIN =
      pNVRAM_FW_ME_CFG_BI->ME_L0_BLK_DENOISE_VAR_TCY_GAIN;
  pHW_ME_REG->me_me_l0_denoise_ctrl5.bits.ME_L0_BLK_DENOISE_SAD_SLK_LOG2 =
      pNVRAM_FW_ME_CFG_BI->ME_L0_BLK_DENOISE_VAR_SLK_LOG2;
  pHW_ME_REG->me_me_l0_denoise_ctrl6.bits.ME_L0_BLK_DENOISE_SAD_SLK_0 =
      pNVRAM_FW_ME_CFG_BI->ME_L0_BLK_DENOISE_VAR_SLK_0;
  pHW_ME_REG->me_me_l0_denoise_ctrl6.bits.ME_L0_BLK_DENOISE_SAD_SLK_64 =
      pNVRAM_FW_ME_CFG_BI->ME_L0_BLK_DENOISE_VAR_SLK_64;
  pHW_ME_REG->me_me_l0_denoise_ctrl6.bits.ME_L0_BLK_DENOISE_SAD_SLK_128 =
      pNVRAM_FW_ME_CFG_BI->ME_L0_BLK_DENOISE_VAR_SLK_128;
  pHW_ME_REG->me_me_l0_denoise_ctrl6.bits.ME_L0_BLK_DENOISE_SAD_SLK_192 =
      pNVRAM_FW_ME_CFG_BI->ME_L0_BLK_DENOISE_VAR_SLK_192;
  pHW_ME_REG->me_me_l0_denoise_ctrl7.bits.ME_L0_BLK_DENOISE_SAD_SLK_256 =
      pNVRAM_FW_ME_CFG_BI->ME_L0_BLK_DENOISE_VAR_SLK_256;

  pHW_ME_REG->me_me_l0_denoise_ctrl7.bits.ME_L0_BLK_DENOISE_AC_SAD_TCY_GAIN =
      pNVRAM_FW_ME_CFG_BI->ME_L0_BLK_DENOISE_VAR_TCY_GAIN;
  pHW_ME_REG->me_me_l0_denoise_ctrl7.bits.ME_L0_BLK_DENOISE_AC_SAD_SLK_LOG2 =
      pNVRAM_FW_ME_CFG_BI->ME_L0_BLK_DENOISE_VAR_SLK_LOG2;
  pHW_ME_REG->me_me_l0_denoise_ctrl7.bits.ME_L0_BLK_DENOISE_AC_SAD_SLK_0 =
      pNVRAM_FW_ME_CFG_BI->ME_L0_BLK_DENOISE_VAR_SLK_0;
  pHW_ME_REG->me_me_l0_denoise_ctrl8.bits.ME_L0_BLK_DENOISE_AC_SAD_SLK_64 =
      pNVRAM_FW_ME_CFG_BI->ME_L0_BLK_DENOISE_VAR_SLK_64;
  pHW_ME_REG->me_me_l0_denoise_ctrl8.bits.ME_L0_BLK_DENOISE_AC_SAD_SLK_128 =
      pNVRAM_FW_ME_CFG_BI->ME_L0_BLK_DENOISE_VAR_SLK_128;
  pHW_ME_REG->me_me_l0_denoise_ctrl8.bits.ME_L0_BLK_DENOISE_AC_SAD_SLK_192 =
      pNVRAM_FW_ME_CFG_BI->ME_L0_BLK_DENOISE_VAR_SLK_192;
  pHW_ME_REG->me_me_l0_denoise_ctrl8.bits.ME_L0_BLK_DENOISE_AC_SAD_SLK_256 =
      pNVRAM_FW_ME_CFG_BI->ME_L0_BLK_DENOISE_VAR_SLK_256;

  pHW_ME_REG->me_me_l1_denoise_ctrl5.bits.ME_L1_BLK_DENOISE_SAD_TCY_GAIN =
      pNVRAM_FW_ME_CFG_BI->ME_L1_BLK_DENOISE_VAR_TCY_GAIN;
  pHW_ME_REG->me_me_l1_denoise_ctrl5.bits.ME_L1_BLK_DENOISE_SAD_SLK_LOG2 =
      pNVRAM_FW_ME_CFG_BI->ME_L1_BLK_DENOISE_VAR_SLK_LOG2;
  pHW_ME_REG->me_me_l1_denoise_ctrl6.bits.ME_L1_BLK_DENOISE_SAD_SLK_0 =
      pNVRAM_FW_ME_CFG_BI->ME_L1_BLK_DENOISE_VAR_SLK_0;
  pHW_ME_REG->me_me_l1_denoise_ctrl6.bits.ME_L1_BLK_DENOISE_SAD_SLK_64 =
      pNVRAM_FW_ME_CFG_BI->ME_L1_BLK_DENOISE_VAR_SLK_64;
  pHW_ME_REG->me_me_l1_denoise_ctrl6.bits.ME_L1_BLK_DENOISE_SAD_SLK_128 =
      pNVRAM_FW_ME_CFG_BI->ME_L1_BLK_DENOISE_VAR_SLK_128;
  pHW_ME_REG->me_me_l1_denoise_ctrl6.bits.ME_L1_BLK_DENOISE_SAD_SLK_192 =
      pNVRAM_FW_ME_CFG_BI->ME_L1_BLK_DENOISE_VAR_SLK_192;
  pHW_ME_REG->me_me_l1_denoise_ctrl7.bits.ME_L1_BLK_DENOISE_SAD_SLK_256 =
      pNVRAM_FW_ME_CFG_BI->ME_L1_BLK_DENOISE_VAR_SLK_256;

  pHW_ME_REG->me_me_l1_denoise_ctrl7.bits.ME_L1_BLK_DENOISE_AC_SAD_TCY_GAIN =
      pNVRAM_FW_ME_CFG_BI->ME_L1_BLK_DENOISE_VAR_TCY_GAIN;
  pHW_ME_REG->me_me_l1_denoise_ctrl7.bits.ME_L1_BLK_DENOISE_AC_SAD_SLK_LOG2 =
      pNVRAM_FW_ME_CFG_BI->ME_L1_BLK_DENOISE_VAR_SLK_LOG2;
  pHW_ME_REG->me_me_l1_denoise_ctrl7.bits.ME_L1_BLK_DENOISE_AC_SAD_SLK_0 =
      pNVRAM_FW_ME_CFG_BI->ME_L1_BLK_DENOISE_VAR_SLK_0;
  pHW_ME_REG->me_me_l1_denoise_ctrl8.bits.ME_L1_BLK_DENOISE_AC_SAD_SLK_64 =
      pNVRAM_FW_ME_CFG_BI->ME_L1_BLK_DENOISE_VAR_SLK_64;
  pHW_ME_REG->me_me_l1_denoise_ctrl8.bits.ME_L1_BLK_DENOISE_AC_SAD_SLK_128 =
      pNVRAM_FW_ME_CFG_BI->ME_L1_BLK_DENOISE_VAR_SLK_128;
  pHW_ME_REG->me_me_l1_denoise_ctrl8.bits.ME_L1_BLK_DENOISE_AC_SAD_SLK_192 =
      pNVRAM_FW_ME_CFG_BI->ME_L1_BLK_DENOISE_VAR_SLK_192;
  pHW_ME_REG->me_me_l1_denoise_ctrl8.bits.ME_L1_BLK_DENOISE_AC_SAD_SLK_256 =
      pNVRAM_FW_ME_CFG_BI->ME_L1_BLK_DENOISE_VAR_SLK_256;
}

void fw_me_update_me_mode1(ISP_HW_ME_T* pHW_ME_REG,
                           const MMG_RST* const pMMG_RST,
                           const MUINT32* const pHWME_FST_T_mode0) {
  pHW_ME_REG->me_hw2_apl_ctrl.bits.ME_APPLY_APL_OFFSET_RW =
      pHWME_FST_T_mode0 == NULL ? 0 : static_cast<int>(pHWME_FST_T_mode0[0]);
  pHW_ME_REG->me_me_mmg_param3.bits.ME_MMG_CLUSTER_MV0_X =
      pHWME_FST_T_mode0 == NULL ? 0
      : (static_cast<int>(pHWME_FST_T_mode0[1] << 21)) >> 21;
  pHW_ME_REG->me_me_mmg_param3.bits.ME_MMG_CLUSTER_MV0_Y =
      pHWME_FST_T_mode0 == NULL ? 0
      : (static_cast<int>(pHWME_FST_T_mode0[1] << 7)) >> 23;

  if (pMMG_RST != NULL) {
    pHW_ME_REG->me_me_mmg_model0.bits.ME_MMG_MM_COEF0 = pMMG_RST->COFF[0];
    pHW_ME_REG->me_me_mmg_model1.bits.ME_MMG_MM_COEF1 = pMMG_RST->COFF[1];
    pHW_ME_REG->me_me_mmg_model2.bits.ME_MMG_MM_COEF2 = pMMG_RST->COFF[2];
    pHW_ME_REG->me_me_mmg_model3.bits.ME_MMG_MM_COEF3 = pMMG_RST->COFF[3];
    pHW_ME_REG->me_me_mmg_model4.bits.ME_MMG_MM_COEF4 = pMMG_RST->COFF[4];
    pHW_ME_REG->me_me_mmg_model5.bits.ME_MMG_MM_COEF5 = pMMG_RST->COFF[5];
    pHW_ME_REG->me_me_mmg_model6.bits.ME_MMG_MM_COEF6 = pMMG_RST->COFF[6];
    pHW_ME_REG->me_me_mmg_model7.bits.ME_MMG_MM_COEF7 = pMMG_RST->COFF[7];
    pHW_ME_REG->me_me_mmg_rgn00.bits.ME_MMG_RGN_INLIER_RTO_00 =
        pMMG_RST->INLIER_RTO[0] & 0xFFFF;
    pHW_ME_REG->me_me_mmg_rgn00.bits.ME_MMG_RGN_INLIER_RTO_01 =
        (pMMG_RST->INLIER_RTO[0] >> 16) & 0xFFFF;
    pHW_ME_REG->me_me_mmg_rgn04.bits.ME_MMG_RGN_INLIER_RTO_02 =
        pMMG_RST->INLIER_RTO[1] & 0xFFFF;
    pHW_ME_REG->me_me_mmg_rgn04.bits.ME_MMG_RGN_INLIER_RTO_03 =
        (pMMG_RST->INLIER_RTO[1] >> 16) & 0xFFFF;
    pHW_ME_REG->me_me_mmg_rgn08.bits.ME_MMG_RGN_INLIER_RTO_04 =
        pMMG_RST->INLIER_RTO[2] & 0xFFFF;
    pHW_ME_REG->me_me_mmg_rgn08.bits.ME_MMG_RGN_INLIER_RTO_05 =
        (pMMG_RST->INLIER_RTO[2] >> 16) & 0xFFFF;
    pHW_ME_REG->me_me_mmg_rgn0c.bits.ME_MMG_RGN_INLIER_RTO_06 =
        pMMG_RST->INLIER_RTO[3] & 0xFFFF;
    pHW_ME_REG->me_me_mmg_rgn0c.bits.ME_MMG_RGN_INLIER_RTO_07 =
        (pMMG_RST->INLIER_RTO[3] >> 16) & 0xFFFF;
    pHW_ME_REG->me_me_mmg_rgn10.bits.ME_MMG_RGN_INLIER_RTO_10 =
        pMMG_RST->INLIER_RTO[4] & 0xFFFF;
    pHW_ME_REG->me_me_mmg_rgn10.bits.ME_MMG_RGN_INLIER_RTO_11 =
        (pMMG_RST->INLIER_RTO[4] >> 16) & 0xFFFF;
    pHW_ME_REG->me_me_mmg_rgn14.bits.ME_MMG_RGN_INLIER_RTO_12 =
        pMMG_RST->INLIER_RTO[5] & 0xFFFF;
    pHW_ME_REG->me_me_mmg_rgn14.bits.ME_MMG_RGN_INLIER_RTO_13 =
        (pMMG_RST->INLIER_RTO[5] >> 16) & 0xFFFF;
    pHW_ME_REG->me_me_mmg_rgn18.bits.ME_MMG_RGN_INLIER_RTO_14 =
        pMMG_RST->INLIER_RTO[6] & 0xFFFF;
    pHW_ME_REG->me_me_mmg_rgn18.bits.ME_MMG_RGN_INLIER_RTO_15 =
        (pMMG_RST->INLIER_RTO[6] >> 16) & 0xFFFF;
    pHW_ME_REG->me_me_mmg_rgn1c.bits.ME_MMG_RGN_INLIER_RTO_16 =
        pMMG_RST->INLIER_RTO[7] & 0xFFFF;
    pHW_ME_REG->me_me_mmg_rgn1c.bits.ME_MMG_RGN_INLIER_RTO_17 =
        (pMMG_RST->INLIER_RTO[7] >> 16) & 0xFFFF;
    pHW_ME_REG->me_me_mmg_rgn20.bits.ME_MMG_RGN_INLIER_RTO_20 =
        pMMG_RST->INLIER_RTO[8] & 0xFFFF;
    pHW_ME_REG->me_me_mmg_rgn20.bits.ME_MMG_RGN_INLIER_RTO_21 =
        (pMMG_RST->INLIER_RTO[8] >> 16) & 0xFFFF;
    pHW_ME_REG->me_me_mmg_rgn24.bits.ME_MMG_RGN_INLIER_RTO_22 =
        pMMG_RST->INLIER_RTO[9] & 0xFFFF;
    pHW_ME_REG->me_me_mmg_rgn24.bits.ME_MMG_RGN_INLIER_RTO_23 =
        (pMMG_RST->INLIER_RTO[9] >> 16) & 0xFFFF;
    pHW_ME_REG->me_me_mmg_rgn28.bits.ME_MMG_RGN_INLIER_RTO_24 =
        pMMG_RST->INLIER_RTO[10] & 0xFFFF;
    pHW_ME_REG->me_me_mmg_rgn28.bits.ME_MMG_RGN_INLIER_RTO_25 =
        (pMMG_RST->INLIER_RTO[10] >> 16) & 0xFFFF;
    pHW_ME_REG->me_me_mmg_rgn2c.bits.ME_MMG_RGN_INLIER_RTO_26 =
        pMMG_RST->INLIER_RTO[11] & 0xFFFF;
    pHW_ME_REG->me_me_mmg_rgn2c.bits.ME_MMG_RGN_INLIER_RTO_27 =
        (pMMG_RST->INLIER_RTO[11] >> 16) & 0xFFFF;
    pHW_ME_REG->me_me_mmg_rgn30.bits.ME_MMG_RGN_INLIER_RTO_30 =
        pMMG_RST->INLIER_RTO[12] & 0xFFFF;
    pHW_ME_REG->me_me_mmg_rgn30.bits.ME_MMG_RGN_INLIER_RTO_31 =
        (pMMG_RST->INLIER_RTO[12] >> 16) & 0xFFFF;
    pHW_ME_REG->me_me_mmg_rgn34.bits.ME_MMG_RGN_INLIER_RTO_32 =
        pMMG_RST->INLIER_RTO[13] & 0xFFFF;
    pHW_ME_REG->me_me_mmg_rgn34.bits.ME_MMG_RGN_INLIER_RTO_33 =
        (pMMG_RST->INLIER_RTO[13] >> 16) & 0xFFFF;
    pHW_ME_REG->me_me_mmg_rgn38.bits.ME_MMG_RGN_INLIER_RTO_34 =
        pMMG_RST->INLIER_RTO[14] & 0xFFFF;
    pHW_ME_REG->me_me_mmg_rgn38.bits.ME_MMG_RGN_INLIER_RTO_35 =
        (pMMG_RST->INLIER_RTO[14] >> 16) & 0xFFFF;
    pHW_ME_REG->me_me_mmg_rgn3c.bits.ME_MMG_RGN_INLIER_RTO_36 =
        pMMG_RST->INLIER_RTO[15] & 0xFFFF;
    pHW_ME_REG->me_me_mmg_rgn3c.bits.ME_MMG_RGN_INLIER_RTO_37 =
        (pMMG_RST->INLIER_RTO[15] >> 16) & 0xFFFF;
    pHW_ME_REG->me_me_mmg_rgn40.bits.ME_MMG_RGN_INLIER_RTO_40 =
        pMMG_RST->INLIER_RTO[16] & 0xFFFF;
    pHW_ME_REG->me_me_mmg_rgn40.bits.ME_MMG_RGN_INLIER_RTO_41 =
        (pMMG_RST->INLIER_RTO[16] >> 16) & 0xFFFF;
    pHW_ME_REG->me_me_mmg_rgn44.bits.ME_MMG_RGN_INLIER_RTO_42 =
        pMMG_RST->INLIER_RTO[17] & 0xFFFF;
    pHW_ME_REG->me_me_mmg_rgn44.bits.ME_MMG_RGN_INLIER_RTO_43 =
        (pMMG_RST->INLIER_RTO[17] >> 16) & 0xFFFF;
    pHW_ME_REG->me_me_mmg_rgn48.bits.ME_MMG_RGN_INLIER_RTO_44 =
        pMMG_RST->INLIER_RTO[18] & 0xFFFF;
    pHW_ME_REG->me_me_mmg_rgn48.bits.ME_MMG_RGN_INLIER_RTO_45 =
        (pMMG_RST->INLIER_RTO[18] >> 16) & 0xFFFF;
    pHW_ME_REG->me_me_mmg_rgn4c.bits.ME_MMG_RGN_INLIER_RTO_46 =
        pMMG_RST->INLIER_RTO[19] & 0xFFFF;
    pHW_ME_REG->me_me_mmg_rgn4c.bits.ME_MMG_RGN_INLIER_RTO_47 =
        (pMMG_RST->INLIER_RTO[19] >> 16) & 0xFFFF;
    pHW_ME_REG->me_me_mmg_rgn50.bits.ME_MMG_RGN_INLIER_RTO_50 =
        pMMG_RST->INLIER_RTO[20] & 0xFFFF;
    pHW_ME_REG->me_me_mmg_rgn50.bits.ME_MMG_RGN_INLIER_RTO_51 =
        (pMMG_RST->INLIER_RTO[20] >> 16) & 0xFFFF;
    pHW_ME_REG->me_me_mmg_rgn54.bits.ME_MMG_RGN_INLIER_RTO_52 =
        pMMG_RST->INLIER_RTO[21] & 0xFFFF;
    pHW_ME_REG->me_me_mmg_rgn54.bits.ME_MMG_RGN_INLIER_RTO_53 =
        (pMMG_RST->INLIER_RTO[21] >> 16) & 0xFFFF;
    pHW_ME_REG->me_me_mmg_rgn58.bits.ME_MMG_RGN_INLIER_RTO_54 =
        pMMG_RST->INLIER_RTO[22] & 0xFFFF;
    pHW_ME_REG->me_me_mmg_rgn58.bits.ME_MMG_RGN_INLIER_RTO_55 =
        (pMMG_RST->INLIER_RTO[22] >> 16) & 0xFFFF;
    pHW_ME_REG->me_me_mmg_rgn5c.bits.ME_MMG_RGN_INLIER_RTO_56 =
        pMMG_RST->INLIER_RTO[23] & 0xFFFF;
    pHW_ME_REG->me_me_mmg_rgn5c.bits.ME_MMG_RGN_INLIER_RTO_57 =
        (pMMG_RST->INLIER_RTO[23] >> 16) & 0xFFFF;
    pHW_ME_REG->me_me_mmg_rst0.bits.ME_MMG_MM_GLB_CONF =
        pMMG_RST->GLB_CONF & 0xFFFF;
  }
}

void update_tcy_dep_reg_lv1(ISP_HW_ME_T* pHW_ME_REG,
    const isp_fwmecfgbs_Param* pNVRAM_FW_ME_CFG_BS) {
    pHW_ME_REG->me_me_l0_still_strip_ctrl_1.bits.ME_L0_STIL_SAD_THL =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV1_L0_STIL_SAD_THL;
    pHW_ME_REG->me_me_l0_still_strip_ctrl_1.bits.ME_L0_STIL_SAD_STP =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV1_L0_STIL_SAD_STP;
    pHW_ME_REG->me_me_l0_still_strip_ctrl_1.bits.ME_L0_STIL_AC_SAD_THL =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV1_L0_STIL_AC_SAD_THL;
    pHW_ME_REG->me_me_l0_still_strip_ctrl_1.bits.ME_L0_STIL_AC_SAD_STP =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV1_L0_STIL_AC_SAD_STP;
    pHW_ME_REG->me_me_l0_still_strip_ctrl_2.bits.ME_L0_STIL_HARRIS_TH =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV1_L0_STIL_HARRIS_TH;
    pHW_ME_REG->me_me_l0_still_strip_ctrl_2.bits
        .ME_L0_STIL_EDGE_NOISE_TOL_RATIO =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV1_L0_STIL_EDGE_NOISE_TOL_RATIO;
    pHW_ME_REG->me_me_l0_still_strip_ctrl_2.bits.ME_L0_STIL_EDGE_MAX_NOISE_TOL =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV1_L0_STIL_EDGE_MAX_NOISE_TOL;
    pHW_ME_REG->me_me_l0_still_strip_ctrl_3.bits.ME_L0_STIL_CUR_HOR_EDGE_RATIO =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV1_L0_STIL_CUR_HOR_EDGE_RATIO;
    pHW_ME_REG->me_me_l0_still_strip_ctrl_3.bits.ME_L0_STIL_CUR_VER_EDGE_RATIO =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV1_L0_STIL_CUR_VER_EDGE_RATIO;

    pHW_ME_REG->me_me_l0_var_to_corner_level_ctrl1.bits
        .ME_L0_VAR2CORNER_GAIN_LOG2 =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV1_L0_VAR2CORNER_GAIN_LOG2;
    pHW_ME_REG->me_me_l0_var_to_corner_level_ctrl1.bits
        .ME_L0_VAR2CORNER_LV7_TH =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV1_L0_VAR2CORNER_LV7_TH;
    pHW_ME_REG->me_me_l0_var_to_corner_level_ctrl1.bits
        .ME_L0_VAR2CORNER_LV6_TH =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV1_L0_VAR2CORNER_LV6_TH;
    pHW_ME_REG->me_me_l0_var_to_corner_level_ctrl1.bits
        .ME_L0_VAR2CORNER_LV5_TH =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV1_L0_VAR2CORNER_LV5_TH;
    pHW_ME_REG->me_me_l0_var_to_corner_level_ctrl2.bits
        .ME_L0_VAR2CORNER_LV4_TH =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV1_L0_VAR2CORNER_LV4_TH;
    pHW_ME_REG->me_me_l0_var_to_corner_level_ctrl2.bits
        .ME_L0_VAR2CORNER_LV3_TH =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV1_L0_VAR2CORNER_LV3_TH;
    pHW_ME_REG->me_me_l0_var_to_corner_level_ctrl2.bits
        .ME_L0_VAR2CORNER_LV2_TH =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV1_L0_VAR2CORNER_LV2_TH;
    pHW_ME_REG->me_me_l0_var_to_corner_level_ctrl2.bits
        .ME_L0_VAR2CORNER_LV1_TH =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV1_L0_VAR2CORNER_LV1_TH;
    pHW_ME_REG->me_me_l0_harris_to_corner_level_ctrl1.bits
        .ME_L0_HARRIS2CORNER_LV7_TH =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV1_L0_HARRIS2CORNER_LV7_TH;
    pHW_ME_REG->me_me_l0_harris_to_corner_level_ctrl1.bits
        .ME_L0_HARRIS2CORNER_LV6_TH =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV1_L0_HARRIS2CORNER_LV6_TH;
    pHW_ME_REG->me_me_l0_harris_to_corner_level_ctrl2.bits
        .ME_L0_HARRIS2CORNER_LV5_TH =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV1_L0_HARRIS2CORNER_LV5_TH;
    pHW_ME_REG->me_me_l0_harris_to_corner_level_ctrl2.bits
        .ME_L0_HARRIS2CORNER_LV4_TH =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV1_L0_HARRIS2CORNER_LV4_TH;
    pHW_ME_REG->me_me_l0_harris_to_corner_level_ctrl3.bits
        .ME_L0_HARRIS2CORNER_LV3_TH =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV1_L0_HARRIS2CORNER_LV3_TH;
    pHW_ME_REG->me_me_l0_harris_to_corner_level_ctrl3.bits
        .ME_L0_HARRIS2CORNER_LV2_TH =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV1_L0_HARRIS2CORNER_LV2_TH;
    pHW_ME_REG->me_me_l0_harris_to_corner_level_ctrl4.bits
        .ME_L0_HARRIS2CORNER_LV1_TH =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV1_L0_HARRIS2CORNER_LV1_TH;
    pHW_ME_REG->me_me_l0_harris_to_corner_level_ctrl5.bits
        .ME_L0_HARRIS2CORNER_EDGE_LV2_TH =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV1_L0_HARRIS2CORNER_EDGE_LV2_TH;
    pHW_ME_REG->me_me_l0_harris_to_corner_level_ctrl5.bits
        .ME_L0_HARRIS2CORNER_EDGE_LV2_LV =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV1_L0_HARRIS2CORNER_EDGE_LV2_LV;
    pHW_ME_REG->me_me_l0_harris_to_corner_level_ctrl6.bits
        .ME_L0_HARRIS2CORNER_EDGE_LV1_TH =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV1_L0_HARRIS2CORNER_EDGE_LV1_TH;
    pHW_ME_REG->me_me_l0_harris_to_corner_level_ctrl6.bits
        .ME_L0_HARRIS2CORNER_EDGE_LV1_LV =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV1_L0_HARRIS2CORNER_EDGE_LV1_LV;

    pHW_ME_REG->me_me_l1_still_strip_ctrl_1.bits.ME_L1_STIL_SAD_THL =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV1_L1_STIL_SAD_THL;
    pHW_ME_REG->me_me_l1_still_strip_ctrl_1.bits.ME_L1_STIL_SAD_STP =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV1_L1_STIL_SAD_STP;
    pHW_ME_REG->me_me_l1_still_strip_ctrl_1.bits.ME_L1_STIL_AC_SAD_THL =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV1_L1_STIL_AC_SAD_THL;
    pHW_ME_REG->me_me_l1_still_strip_ctrl_1.bits.ME_L1_STIL_AC_SAD_STP =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV1_L1_STIL_AC_SAD_STP;
    pHW_ME_REG->me_me_l1_still_strip_ctrl_2.bits.ME_L1_STIL_HARRIS_TH =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV1_L1_STIL_HARRIS_TH;
    pHW_ME_REG->me_me_l1_still_strip_ctrl_2.bits
        .ME_L1_STIL_EDGE_NOISE_TOL_RATIO =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV1_L1_STIL_EDGE_NOISE_TOL_RATIO;
    pHW_ME_REG->me_me_l1_still_strip_ctrl_2.bits.ME_L1_STIL_EDGE_MAX_NOISE_TOL =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV1_L1_STIL_EDGE_MAX_NOISE_TOL;
    pHW_ME_REG->me_me_l1_still_strip_ctrl_3.bits.ME_L1_STIL_CUR_HOR_EDGE_RATIO =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV1_L1_STIL_CUR_HOR_EDGE_RATIO;
    pHW_ME_REG->me_me_l1_still_strip_ctrl_3.bits.ME_L1_STIL_CUR_VER_EDGE_RATIO =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV1_L1_STIL_CUR_VER_EDGE_RATIO;

    pHW_ME_REG->me_me_l1_var_to_corner_level_ctrl1.bits
        .ME_L1_VAR2CORNER_GAIN_LOG2 =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV1_L1_VAR2CORNER_GAIN_LOG2;
    pHW_ME_REG->me_me_l1_var_to_corner_level_ctrl1.bits
        .ME_L1_VAR2CORNER_LV7_TH =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV1_L1_VAR2CORNER_LV7_TH;
    pHW_ME_REG->me_me_l1_var_to_corner_level_ctrl1.bits
        .ME_L1_VAR2CORNER_LV6_TH =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV1_L1_VAR2CORNER_LV6_TH;
    pHW_ME_REG->me_me_l1_var_to_corner_level_ctrl1.bits
        .ME_L1_VAR2CORNER_LV5_TH =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV1_L1_VAR2CORNER_LV5_TH;
    pHW_ME_REG->me_me_l1_var_to_corner_level_ctrl2.bits
        .ME_L1_VAR2CORNER_LV4_TH =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV1_L1_VAR2CORNER_LV4_TH;
    pHW_ME_REG->me_me_l1_var_to_corner_level_ctrl2.bits
        .ME_L1_VAR2CORNER_LV3_TH =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV1_L1_VAR2CORNER_LV3_TH;
    pHW_ME_REG->me_me_l1_var_to_corner_level_ctrl2.bits
        .ME_L1_VAR2CORNER_LV2_TH =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV1_L1_VAR2CORNER_LV2_TH;
    pHW_ME_REG->me_me_l1_var_to_corner_level_ctrl2.bits
        .ME_L1_VAR2CORNER_LV1_TH =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV1_L1_VAR2CORNER_LV1_TH;
    pHW_ME_REG->me_me_l1_harris_to_corner_level_ctrl1.bits
        .ME_L1_HARRIS2CORNER_LV7_TH =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV1_L1_HARRIS2CORNER_LV7_TH;
    pHW_ME_REG->me_me_l1_harris_to_corner_level_ctrl1.bits
        .ME_L1_HARRIS2CORNER_LV6_TH =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV1_L1_HARRIS2CORNER_LV6_TH;
    pHW_ME_REG->me_me_l1_harris_to_corner_level_ctrl2.bits
        .ME_L1_HARRIS2CORNER_LV5_TH =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV1_L1_HARRIS2CORNER_LV5_TH;
    pHW_ME_REG->me_me_l1_harris_to_corner_level_ctrl2.bits
        .ME_L1_HARRIS2CORNER_LV4_TH =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV1_L1_HARRIS2CORNER_LV4_TH;
    pHW_ME_REG->me_me_l1_harris_to_corner_level_ctrl3.bits
        .ME_L1_HARRIS2CORNER_LV3_TH =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV1_L1_HARRIS2CORNER_LV3_TH;
    pHW_ME_REG->me_me_l1_harris_to_corner_level_ctrl3.bits
        .ME_L1_HARRIS2CORNER_LV2_TH =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV1_L1_HARRIS2CORNER_LV2_TH;
    pHW_ME_REG->me_me_l1_harris_to_corner_level_ctrl4.bits
        .ME_L1_HARRIS2CORNER_LV1_TH =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV1_L1_HARRIS2CORNER_LV1_TH;
    pHW_ME_REG->me_me_l1_harris_to_corner_level_ctrl5.bits
        .ME_L1_HARRIS2CORNER_EDGE_LV2_TH =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV1_L1_HARRIS2CORNER_EDGE_LV2_TH;
    pHW_ME_REG->me_me_l1_harris_to_corner_level_ctrl5.bits
        .ME_L1_HARRIS2CORNER_EDGE_LV2_LV =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV1_L1_HARRIS2CORNER_EDGE_LV2_LV;
    pHW_ME_REG->me_me_l1_harris_to_corner_level_ctrl6.bits
        .ME_L1_HARRIS2CORNER_EDGE_LV1_TH =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV1_L1_HARRIS2CORNER_EDGE_LV1_TH;
    pHW_ME_REG->me_me_l1_harris_to_corner_level_ctrl6.bits
        .ME_L1_HARRIS2CORNER_EDGE_LV1_LV =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV1_L1_HARRIS2CORNER_EDGE_LV1_LV;

    pHW_ME_REG->me_me_fmb_param0.bits.ME_FMB_RESP_THL_1 =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV1_FMB_RESP_THL_1;
    pHW_ME_REG->me_me_fmb_param0.bits.ME_FMB_RESP_THL_2 =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV1_FMB_RESP_THL_2;
    pHW_ME_REG->me_me_fmb_param0.bits.ME_FMB_DS16_WEIGHT =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV1_FMB_DS16_WEIGHT;
    pHW_ME_REG->me_me_fmb_param0.bits.ME_FMB_BLK_LVL_THL =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV1_FMB_BLK_LVL_THL;
    pHW_ME_REG->me_me_fmb_param1.bits.ME_FMB_CENSUS_OFST =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV1_FMB_CENSUS_OFST;
    pHW_ME_REG->me_me_fmb_param1.bits.ME_FMB_CENSUS_THL =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV1_FMB_CENSUS_THL;
    pHW_ME_REG->me_me_fmb_param1.bits.ME_FMB_RESP_GAIN =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV1_FMB_RESP_GAIN;
    pHW_ME_REG->me_me_fmb_param1.bits.ME_FMB_RESP_SHIFT =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV1_FMB_RESP_SHIFT;
}

void update_tcy_dep_reg_lv2(ISP_HW_ME_T* pHW_ME_REG,
    const isp_fwmecfgbs_Param* pNVRAM_FW_ME_CFG_BS) {
    pHW_ME_REG->me_me_l0_still_strip_ctrl_1.bits.ME_L0_STIL_SAD_THL =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV2_L0_STIL_SAD_THL;
    pHW_ME_REG->me_me_l0_still_strip_ctrl_1.bits.ME_L0_STIL_SAD_STP =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV2_L0_STIL_SAD_STP;
    pHW_ME_REG->me_me_l0_still_strip_ctrl_1.bits.ME_L0_STIL_AC_SAD_THL =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV2_L0_STIL_AC_SAD_THL;
    pHW_ME_REG->me_me_l0_still_strip_ctrl_1.bits.ME_L0_STIL_AC_SAD_STP =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV2_L0_STIL_AC_SAD_STP;
    pHW_ME_REG->me_me_l0_still_strip_ctrl_2.bits.ME_L0_STIL_HARRIS_TH =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV2_L0_STIL_HARRIS_TH;
    pHW_ME_REG->me_me_l0_still_strip_ctrl_2.bits
        .ME_L0_STIL_EDGE_NOISE_TOL_RATIO =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV2_L0_STIL_EDGE_NOISE_TOL_RATIO;
    pHW_ME_REG->me_me_l0_still_strip_ctrl_2.bits.ME_L0_STIL_EDGE_MAX_NOISE_TOL =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV2_L0_STIL_EDGE_MAX_NOISE_TOL;
    pHW_ME_REG->me_me_l0_still_strip_ctrl_3.bits.ME_L0_STIL_CUR_HOR_EDGE_RATIO =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV2_L0_STIL_CUR_HOR_EDGE_RATIO;
    pHW_ME_REG->me_me_l0_still_strip_ctrl_3.bits.ME_L0_STIL_CUR_VER_EDGE_RATIO =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV2_L0_STIL_CUR_VER_EDGE_RATIO;

    pHW_ME_REG->me_me_l0_var_to_corner_level_ctrl1.bits
        .ME_L0_VAR2CORNER_GAIN_LOG2 =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV2_L0_VAR2CORNER_GAIN_LOG2;
    pHW_ME_REG->me_me_l0_var_to_corner_level_ctrl1.bits
        .ME_L0_VAR2CORNER_LV7_TH =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV2_L0_VAR2CORNER_LV7_TH;
    pHW_ME_REG->me_me_l0_var_to_corner_level_ctrl1.bits
        .ME_L0_VAR2CORNER_LV6_TH =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV2_L0_VAR2CORNER_LV6_TH;
    pHW_ME_REG->me_me_l0_var_to_corner_level_ctrl1.bits
        .ME_L0_VAR2CORNER_LV5_TH =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV2_L0_VAR2CORNER_LV5_TH;
    pHW_ME_REG->me_me_l0_var_to_corner_level_ctrl2.bits
        .ME_L0_VAR2CORNER_LV4_TH =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV2_L0_VAR2CORNER_LV4_TH;
    pHW_ME_REG->me_me_l0_var_to_corner_level_ctrl2.bits
        .ME_L0_VAR2CORNER_LV3_TH =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV2_L0_VAR2CORNER_LV3_TH;
    pHW_ME_REG->me_me_l0_var_to_corner_level_ctrl2.bits
        .ME_L0_VAR2CORNER_LV2_TH =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV2_L0_VAR2CORNER_LV2_TH;
    pHW_ME_REG->me_me_l0_var_to_corner_level_ctrl2.bits
        .ME_L0_VAR2CORNER_LV1_TH =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV2_L0_VAR2CORNER_LV1_TH;
    pHW_ME_REG->me_me_l0_harris_to_corner_level_ctrl1.bits
        .ME_L0_HARRIS2CORNER_LV7_TH =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV2_L0_HARRIS2CORNER_LV7_TH;
    pHW_ME_REG->me_me_l0_harris_to_corner_level_ctrl1.bits
        .ME_L0_HARRIS2CORNER_LV6_TH =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV2_L0_HARRIS2CORNER_LV6_TH;
    pHW_ME_REG->me_me_l0_harris_to_corner_level_ctrl2.bits
        .ME_L0_HARRIS2CORNER_LV5_TH =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV2_L0_HARRIS2CORNER_LV5_TH;
    pHW_ME_REG->me_me_l0_harris_to_corner_level_ctrl2.bits
        .ME_L0_HARRIS2CORNER_LV4_TH =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV2_L0_HARRIS2CORNER_LV4_TH;
    pHW_ME_REG->me_me_l0_harris_to_corner_level_ctrl3.bits
        .ME_L0_HARRIS2CORNER_LV3_TH =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV2_L0_HARRIS2CORNER_LV3_TH;
    pHW_ME_REG->me_me_l0_harris_to_corner_level_ctrl3.bits
        .ME_L0_HARRIS2CORNER_LV2_TH =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV2_L0_HARRIS2CORNER_LV2_TH;
    pHW_ME_REG->me_me_l0_harris_to_corner_level_ctrl4.bits
        .ME_L0_HARRIS2CORNER_LV1_TH =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV2_L0_HARRIS2CORNER_LV1_TH;
    pHW_ME_REG->me_me_l0_harris_to_corner_level_ctrl5.bits
        .ME_L0_HARRIS2CORNER_EDGE_LV2_TH =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV2_L0_HARRIS2CORNER_EDGE_LV2_TH;
    pHW_ME_REG->me_me_l0_harris_to_corner_level_ctrl5.bits
        .ME_L0_HARRIS2CORNER_EDGE_LV2_LV =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV2_L0_HARRIS2CORNER_EDGE_LV2_LV;
    pHW_ME_REG->me_me_l0_harris_to_corner_level_ctrl6.bits
        .ME_L0_HARRIS2CORNER_EDGE_LV1_TH =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV2_L0_HARRIS2CORNER_EDGE_LV1_TH;
    pHW_ME_REG->me_me_l0_harris_to_corner_level_ctrl6.bits
        .ME_L0_HARRIS2CORNER_EDGE_LV1_LV =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV2_L0_HARRIS2CORNER_EDGE_LV1_LV;

    pHW_ME_REG->me_me_l1_still_strip_ctrl_1.bits.ME_L1_STIL_SAD_THL =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV2_L1_STIL_SAD_THL;
    pHW_ME_REG->me_me_l1_still_strip_ctrl_1.bits.ME_L1_STIL_SAD_STP =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV2_L1_STIL_SAD_STP;
    pHW_ME_REG->me_me_l1_still_strip_ctrl_1.bits.ME_L1_STIL_AC_SAD_THL =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV2_L1_STIL_AC_SAD_THL;
    pHW_ME_REG->me_me_l1_still_strip_ctrl_1.bits.ME_L1_STIL_AC_SAD_STP =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV2_L1_STIL_AC_SAD_STP;
    pHW_ME_REG->me_me_l1_still_strip_ctrl_2.bits.ME_L1_STIL_HARRIS_TH =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV2_L1_STIL_HARRIS_TH;
    pHW_ME_REG->me_me_l1_still_strip_ctrl_2.bits
        .ME_L1_STIL_EDGE_NOISE_TOL_RATIO =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV2_L1_STIL_EDGE_NOISE_TOL_RATIO;
    pHW_ME_REG->me_me_l1_still_strip_ctrl_2.bits.ME_L1_STIL_EDGE_MAX_NOISE_TOL =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV2_L1_STIL_EDGE_MAX_NOISE_TOL;
    pHW_ME_REG->me_me_l1_still_strip_ctrl_3.bits.ME_L1_STIL_CUR_HOR_EDGE_RATIO =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV2_L1_STIL_CUR_HOR_EDGE_RATIO;
    pHW_ME_REG->me_me_l1_still_strip_ctrl_3.bits.ME_L1_STIL_CUR_VER_EDGE_RATIO =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV2_L1_STIL_CUR_VER_EDGE_RATIO;

    pHW_ME_REG->me_me_l1_var_to_corner_level_ctrl1.bits
        .ME_L1_VAR2CORNER_GAIN_LOG2 =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV2_L1_VAR2CORNER_GAIN_LOG2;
    pHW_ME_REG->me_me_l1_var_to_corner_level_ctrl1.bits
        .ME_L1_VAR2CORNER_LV7_TH =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV2_L1_VAR2CORNER_LV7_TH;
    pHW_ME_REG->me_me_l1_var_to_corner_level_ctrl1.bits
        .ME_L1_VAR2CORNER_LV6_TH =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV2_L1_VAR2CORNER_LV6_TH;
    pHW_ME_REG->me_me_l1_var_to_corner_level_ctrl1.bits
        .ME_L1_VAR2CORNER_LV5_TH =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV2_L1_VAR2CORNER_LV5_TH;
    pHW_ME_REG->me_me_l1_var_to_corner_level_ctrl2.bits
        .ME_L1_VAR2CORNER_LV4_TH =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV2_L1_VAR2CORNER_LV4_TH;
    pHW_ME_REG->me_me_l1_var_to_corner_level_ctrl2.bits
        .ME_L1_VAR2CORNER_LV3_TH =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV2_L1_VAR2CORNER_LV3_TH;
    pHW_ME_REG->me_me_l1_var_to_corner_level_ctrl2.bits
        .ME_L1_VAR2CORNER_LV2_TH =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV2_L1_VAR2CORNER_LV2_TH;
    pHW_ME_REG->me_me_l1_var_to_corner_level_ctrl2.bits
        .ME_L1_VAR2CORNER_LV1_TH =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV2_L1_VAR2CORNER_LV1_TH;
    pHW_ME_REG->me_me_l1_harris_to_corner_level_ctrl1.bits
        .ME_L1_HARRIS2CORNER_LV7_TH =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV2_L1_HARRIS2CORNER_LV7_TH;
    pHW_ME_REG->me_me_l1_harris_to_corner_level_ctrl1.bits
        .ME_L1_HARRIS2CORNER_LV6_TH =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV2_L1_HARRIS2CORNER_LV6_TH;
    pHW_ME_REG->me_me_l1_harris_to_corner_level_ctrl2.bits
        .ME_L1_HARRIS2CORNER_LV5_TH =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV2_L1_HARRIS2CORNER_LV5_TH;
    pHW_ME_REG->me_me_l1_harris_to_corner_level_ctrl2.bits
        .ME_L1_HARRIS2CORNER_LV4_TH =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV2_L1_HARRIS2CORNER_LV4_TH;
    pHW_ME_REG->me_me_l1_harris_to_corner_level_ctrl3.bits
        .ME_L1_HARRIS2CORNER_LV3_TH =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV2_L1_HARRIS2CORNER_LV3_TH;
    pHW_ME_REG->me_me_l1_harris_to_corner_level_ctrl3.bits
        .ME_L1_HARRIS2CORNER_LV2_TH =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV2_L1_HARRIS2CORNER_LV2_TH;
    pHW_ME_REG->me_me_l1_harris_to_corner_level_ctrl4.bits
        .ME_L1_HARRIS2CORNER_LV1_TH =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV2_L1_HARRIS2CORNER_LV1_TH;
    pHW_ME_REG->me_me_l1_harris_to_corner_level_ctrl5.bits
        .ME_L1_HARRIS2CORNER_EDGE_LV2_TH =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV2_L1_HARRIS2CORNER_EDGE_LV2_TH;
    pHW_ME_REG->me_me_l1_harris_to_corner_level_ctrl5.bits
        .ME_L1_HARRIS2CORNER_EDGE_LV2_LV =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV2_L1_HARRIS2CORNER_EDGE_LV2_LV;
    pHW_ME_REG->me_me_l1_harris_to_corner_level_ctrl6.bits
        .ME_L1_HARRIS2CORNER_EDGE_LV1_TH =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV2_L1_HARRIS2CORNER_EDGE_LV1_TH;
    pHW_ME_REG->me_me_l1_harris_to_corner_level_ctrl6.bits
        .ME_L1_HARRIS2CORNER_EDGE_LV1_LV =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV2_L1_HARRIS2CORNER_EDGE_LV1_LV;

    pHW_ME_REG->me_me_fmb_param0.bits.ME_FMB_RESP_THL_1 =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV2_FMB_RESP_THL_1;
    pHW_ME_REG->me_me_fmb_param0.bits.ME_FMB_RESP_THL_2 =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV2_FMB_RESP_THL_2;
    pHW_ME_REG->me_me_fmb_param0.bits.ME_FMB_DS16_WEIGHT =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV2_FMB_DS16_WEIGHT;
    pHW_ME_REG->me_me_fmb_param0.bits.ME_FMB_BLK_LVL_THL =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV2_FMB_BLK_LVL_THL;
    pHW_ME_REG->me_me_fmb_param1.bits.ME_FMB_CENSUS_OFST =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV2_FMB_CENSUS_OFST;
    pHW_ME_REG->me_me_fmb_param1.bits.ME_FMB_CENSUS_THL =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV2_FMB_CENSUS_THL;
    pHW_ME_REG->me_me_fmb_param1.bits.ME_FMB_RESP_GAIN =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV2_FMB_RESP_GAIN;
    pHW_ME_REG->me_me_fmb_param1.bits.ME_FMB_RESP_SHIFT =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV2_FMB_RESP_SHIFT;
}

void update_tcy_dep_reg_lv3(ISP_HW_ME_T* pHW_ME_REG,
    const isp_fwmecfgbs_Param* pNVRAM_FW_ME_CFG_BS) {
    pHW_ME_REG->me_me_l0_still_strip_ctrl_1.bits.ME_L0_STIL_SAD_THL =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV3_L0_STIL_SAD_THL;
    pHW_ME_REG->me_me_l0_still_strip_ctrl_1.bits.ME_L0_STIL_SAD_STP =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV3_L0_STIL_SAD_STP;
    pHW_ME_REG->me_me_l0_still_strip_ctrl_1.bits.ME_L0_STIL_AC_SAD_THL =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV3_L0_STIL_AC_SAD_THL;
    pHW_ME_REG->me_me_l0_still_strip_ctrl_1.bits.ME_L0_STIL_AC_SAD_STP =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV3_L0_STIL_AC_SAD_STP;
    pHW_ME_REG->me_me_l0_still_strip_ctrl_2.bits.ME_L0_STIL_HARRIS_TH =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV3_L0_STIL_HARRIS_TH;
    pHW_ME_REG->me_me_l0_still_strip_ctrl_2.bits
        .ME_L0_STIL_EDGE_NOISE_TOL_RATIO =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV3_L0_STIL_EDGE_NOISE_TOL_RATIO;
    pHW_ME_REG->me_me_l0_still_strip_ctrl_2.bits.ME_L0_STIL_EDGE_MAX_NOISE_TOL =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV3_L0_STIL_EDGE_MAX_NOISE_TOL;
    pHW_ME_REG->me_me_l0_still_strip_ctrl_3.bits.ME_L0_STIL_CUR_HOR_EDGE_RATIO =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV3_L0_STIL_CUR_HOR_EDGE_RATIO;
    pHW_ME_REG->me_me_l0_still_strip_ctrl_3.bits.ME_L0_STIL_CUR_VER_EDGE_RATIO =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV3_L0_STIL_CUR_VER_EDGE_RATIO;

    pHW_ME_REG->me_me_l0_var_to_corner_level_ctrl1.bits
        .ME_L0_VAR2CORNER_GAIN_LOG2 =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV3_L0_VAR2CORNER_GAIN_LOG2;
    pHW_ME_REG->me_me_l0_var_to_corner_level_ctrl1.bits
        .ME_L0_VAR2CORNER_LV7_TH =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV3_L0_VAR2CORNER_LV7_TH;
    pHW_ME_REG->me_me_l0_var_to_corner_level_ctrl1.bits
        .ME_L0_VAR2CORNER_LV6_TH =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV3_L0_VAR2CORNER_LV6_TH;
    pHW_ME_REG->me_me_l0_var_to_corner_level_ctrl1.bits
        .ME_L0_VAR2CORNER_LV5_TH =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV3_L0_VAR2CORNER_LV5_TH;
    pHW_ME_REG->me_me_l0_var_to_corner_level_ctrl2.bits
        .ME_L0_VAR2CORNER_LV4_TH =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV3_L0_VAR2CORNER_LV4_TH;
    pHW_ME_REG->me_me_l0_var_to_corner_level_ctrl2.bits
        .ME_L0_VAR2CORNER_LV3_TH =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV3_L0_VAR2CORNER_LV3_TH;
    pHW_ME_REG->me_me_l0_var_to_corner_level_ctrl2.bits
        .ME_L0_VAR2CORNER_LV2_TH =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV3_L0_VAR2CORNER_LV2_TH;
    pHW_ME_REG->me_me_l0_var_to_corner_level_ctrl2.bits
        .ME_L0_VAR2CORNER_LV1_TH =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV3_L0_VAR2CORNER_LV1_TH;
    pHW_ME_REG->me_me_l0_harris_to_corner_level_ctrl1.bits
        .ME_L0_HARRIS2CORNER_LV7_TH =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV3_L0_HARRIS2CORNER_LV7_TH;
    pHW_ME_REG->me_me_l0_harris_to_corner_level_ctrl1.bits
        .ME_L0_HARRIS2CORNER_LV6_TH =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV3_L0_HARRIS2CORNER_LV6_TH;
    pHW_ME_REG->me_me_l0_harris_to_corner_level_ctrl2.bits
        .ME_L0_HARRIS2CORNER_LV5_TH =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV3_L0_HARRIS2CORNER_LV5_TH;
    pHW_ME_REG->me_me_l0_harris_to_corner_level_ctrl2.bits
        .ME_L0_HARRIS2CORNER_LV4_TH =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV3_L0_HARRIS2CORNER_LV4_TH;
    pHW_ME_REG->me_me_l0_harris_to_corner_level_ctrl3.bits
        .ME_L0_HARRIS2CORNER_LV3_TH =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV3_L0_HARRIS2CORNER_LV3_TH;
    pHW_ME_REG->me_me_l0_harris_to_corner_level_ctrl3.bits
        .ME_L0_HARRIS2CORNER_LV2_TH =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV3_L0_HARRIS2CORNER_LV2_TH;
    pHW_ME_REG->me_me_l0_harris_to_corner_level_ctrl4.bits
        .ME_L0_HARRIS2CORNER_LV1_TH =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV3_L0_HARRIS2CORNER_LV1_TH;
    pHW_ME_REG->me_me_l0_harris_to_corner_level_ctrl5.bits
        .ME_L0_HARRIS2CORNER_EDGE_LV2_TH =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV3_L0_HARRIS2CORNER_EDGE_LV2_TH;
    pHW_ME_REG->me_me_l0_harris_to_corner_level_ctrl5.bits
        .ME_L0_HARRIS2CORNER_EDGE_LV2_LV =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV3_L0_HARRIS2CORNER_EDGE_LV2_LV;
    pHW_ME_REG->me_me_l0_harris_to_corner_level_ctrl6.bits
        .ME_L0_HARRIS2CORNER_EDGE_LV1_TH =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV3_L0_HARRIS2CORNER_EDGE_LV1_TH;
    pHW_ME_REG->me_me_l0_harris_to_corner_level_ctrl6.bits
        .ME_L0_HARRIS2CORNER_EDGE_LV1_LV =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV3_L0_HARRIS2CORNER_EDGE_LV1_LV;

    pHW_ME_REG->me_me_l1_still_strip_ctrl_1.bits.ME_L1_STIL_SAD_THL =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV3_L1_STIL_SAD_THL;
    pHW_ME_REG->me_me_l1_still_strip_ctrl_1.bits.ME_L1_STIL_SAD_STP =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV3_L1_STIL_SAD_STP;
    pHW_ME_REG->me_me_l1_still_strip_ctrl_1.bits.ME_L1_STIL_AC_SAD_THL =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV3_L1_STIL_AC_SAD_THL;
    pHW_ME_REG->me_me_l1_still_strip_ctrl_1.bits.ME_L1_STIL_AC_SAD_STP =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV3_L1_STIL_AC_SAD_STP;
    pHW_ME_REG->me_me_l1_still_strip_ctrl_2.bits.ME_L1_STIL_HARRIS_TH =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV3_L1_STIL_HARRIS_TH;
    pHW_ME_REG->me_me_l1_still_strip_ctrl_2.bits
        .ME_L1_STIL_EDGE_NOISE_TOL_RATIO =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV3_L1_STIL_EDGE_NOISE_TOL_RATIO;
    pHW_ME_REG->me_me_l1_still_strip_ctrl_2.bits.ME_L1_STIL_EDGE_MAX_NOISE_TOL =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV3_L1_STIL_EDGE_MAX_NOISE_TOL;
    pHW_ME_REG->me_me_l1_still_strip_ctrl_3.bits.ME_L1_STIL_CUR_HOR_EDGE_RATIO =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV3_L1_STIL_CUR_HOR_EDGE_RATIO;
    pHW_ME_REG->me_me_l1_still_strip_ctrl_3.bits.ME_L1_STIL_CUR_VER_EDGE_RATIO =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV3_L1_STIL_CUR_VER_EDGE_RATIO;

    pHW_ME_REG->me_me_l1_var_to_corner_level_ctrl1.bits
        .ME_L1_VAR2CORNER_GAIN_LOG2 =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV3_L1_VAR2CORNER_GAIN_LOG2;
    pHW_ME_REG->me_me_l1_var_to_corner_level_ctrl1.bits
        .ME_L1_VAR2CORNER_LV7_TH =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV3_L1_VAR2CORNER_LV7_TH;
    pHW_ME_REG->me_me_l1_var_to_corner_level_ctrl1.bits
        .ME_L1_VAR2CORNER_LV6_TH =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV3_L1_VAR2CORNER_LV6_TH;
    pHW_ME_REG->me_me_l1_var_to_corner_level_ctrl1.bits
        .ME_L1_VAR2CORNER_LV5_TH =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV3_L1_VAR2CORNER_LV5_TH;
    pHW_ME_REG->me_me_l1_var_to_corner_level_ctrl2.bits
        .ME_L1_VAR2CORNER_LV4_TH =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV3_L1_VAR2CORNER_LV4_TH;
    pHW_ME_REG->me_me_l1_var_to_corner_level_ctrl2.bits
        .ME_L1_VAR2CORNER_LV3_TH =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV3_L1_VAR2CORNER_LV3_TH;
    pHW_ME_REG->me_me_l1_var_to_corner_level_ctrl2.bits
        .ME_L1_VAR2CORNER_LV2_TH =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV3_L1_VAR2CORNER_LV2_TH;
    pHW_ME_REG->me_me_l1_var_to_corner_level_ctrl2.bits
        .ME_L1_VAR2CORNER_LV1_TH =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV3_L1_VAR2CORNER_LV1_TH;
    pHW_ME_REG->me_me_l1_harris_to_corner_level_ctrl1.bits
        .ME_L1_HARRIS2CORNER_LV7_TH =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV3_L1_HARRIS2CORNER_LV7_TH;
    pHW_ME_REG->me_me_l1_harris_to_corner_level_ctrl1.bits
        .ME_L1_HARRIS2CORNER_LV6_TH =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV3_L1_HARRIS2CORNER_LV6_TH;
    pHW_ME_REG->me_me_l1_harris_to_corner_level_ctrl2.bits
        .ME_L1_HARRIS2CORNER_LV5_TH =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV3_L1_HARRIS2CORNER_LV5_TH;
    pHW_ME_REG->me_me_l1_harris_to_corner_level_ctrl2.bits
        .ME_L1_HARRIS2CORNER_LV4_TH =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV3_L1_HARRIS2CORNER_LV4_TH;
    pHW_ME_REG->me_me_l1_harris_to_corner_level_ctrl3.bits
        .ME_L1_HARRIS2CORNER_LV3_TH =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV3_L1_HARRIS2CORNER_LV3_TH;
    pHW_ME_REG->me_me_l1_harris_to_corner_level_ctrl3.bits
        .ME_L1_HARRIS2CORNER_LV2_TH =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV3_L1_HARRIS2CORNER_LV2_TH;
    pHW_ME_REG->me_me_l1_harris_to_corner_level_ctrl4.bits
        .ME_L1_HARRIS2CORNER_LV1_TH =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV3_L1_HARRIS2CORNER_LV1_TH;
    pHW_ME_REG->me_me_l1_harris_to_corner_level_ctrl5.bits
        .ME_L1_HARRIS2CORNER_EDGE_LV2_TH =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV3_L1_HARRIS2CORNER_EDGE_LV2_TH;
    pHW_ME_REG->me_me_l1_harris_to_corner_level_ctrl5.bits
        .ME_L1_HARRIS2CORNER_EDGE_LV2_LV =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV3_L1_HARRIS2CORNER_EDGE_LV2_LV;
    pHW_ME_REG->me_me_l1_harris_to_corner_level_ctrl6.bits
        .ME_L1_HARRIS2CORNER_EDGE_LV1_TH =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV3_L1_HARRIS2CORNER_EDGE_LV1_TH;
    pHW_ME_REG->me_me_l1_harris_to_corner_level_ctrl6.bits
        .ME_L1_HARRIS2CORNER_EDGE_LV1_LV =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV3_L1_HARRIS2CORNER_EDGE_LV1_LV;

    pHW_ME_REG->me_me_fmb_param0.bits.ME_FMB_RESP_THL_1 =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV3_FMB_RESP_THL_1;
    pHW_ME_REG->me_me_fmb_param0.bits.ME_FMB_RESP_THL_2 =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV3_FMB_RESP_THL_2;
    pHW_ME_REG->me_me_fmb_param0.bits.ME_FMB_DS16_WEIGHT =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV3_FMB_DS16_WEIGHT;
    pHW_ME_REG->me_me_fmb_param0.bits.ME_FMB_BLK_LVL_THL =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV3_FMB_BLK_LVL_THL;
    pHW_ME_REG->me_me_fmb_param1.bits.ME_FMB_CENSUS_OFST =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV3_FMB_CENSUS_OFST;
    pHW_ME_REG->me_me_fmb_param1.bits.ME_FMB_CENSUS_THL =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV3_FMB_CENSUS_THL;
    pHW_ME_REG->me_me_fmb_param1.bits.ME_FMB_RESP_GAIN =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV3_FMB_RESP_GAIN;
    pHW_ME_REG->me_me_fmb_param1.bits.ME_FMB_RESP_SHIFT =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV3_FMB_RESP_SHIFT;
}

void update_tcy_dep_reg_lv4(ISP_HW_ME_T* pHW_ME_REG,
    const isp_fwmecfgbs_Param* pNVRAM_FW_ME_CFG_BS) {
    pHW_ME_REG->me_me_l0_still_strip_ctrl_1.bits.ME_L0_STIL_SAD_THL =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV4_L0_STIL_SAD_THL;
    pHW_ME_REG->me_me_l0_still_strip_ctrl_1.bits.ME_L0_STIL_SAD_STP =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV4_L0_STIL_SAD_STP;
    pHW_ME_REG->me_me_l0_still_strip_ctrl_1.bits.ME_L0_STIL_AC_SAD_THL =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV4_L0_STIL_AC_SAD_THL;
    pHW_ME_REG->me_me_l0_still_strip_ctrl_1.bits.ME_L0_STIL_AC_SAD_STP =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV4_L0_STIL_AC_SAD_STP;
    pHW_ME_REG->me_me_l0_still_strip_ctrl_2.bits.ME_L0_STIL_HARRIS_TH =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV4_L0_STIL_HARRIS_TH;
    pHW_ME_REG->me_me_l0_still_strip_ctrl_2.bits
        .ME_L0_STIL_EDGE_NOISE_TOL_RATIO =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV4_L0_STIL_EDGE_NOISE_TOL_RATIO;
    pHW_ME_REG->me_me_l0_still_strip_ctrl_2.bits.ME_L0_STIL_EDGE_MAX_NOISE_TOL =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV4_L0_STIL_EDGE_MAX_NOISE_TOL;
    pHW_ME_REG->me_me_l0_still_strip_ctrl_3.bits.ME_L0_STIL_CUR_HOR_EDGE_RATIO =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV4_L0_STIL_CUR_HOR_EDGE_RATIO;
    pHW_ME_REG->me_me_l0_still_strip_ctrl_3.bits.ME_L0_STIL_CUR_VER_EDGE_RATIO =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV4_L0_STIL_CUR_VER_EDGE_RATIO;

    pHW_ME_REG->me_me_l0_var_to_corner_level_ctrl1.bits
        .ME_L0_VAR2CORNER_GAIN_LOG2 =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV4_L0_VAR2CORNER_GAIN_LOG2;
    pHW_ME_REG->me_me_l0_var_to_corner_level_ctrl1.bits
        .ME_L0_VAR2CORNER_LV7_TH =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV4_L0_VAR2CORNER_LV7_TH;
    pHW_ME_REG->me_me_l0_var_to_corner_level_ctrl1.bits
        .ME_L0_VAR2CORNER_LV6_TH =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV4_L0_VAR2CORNER_LV6_TH;
    pHW_ME_REG->me_me_l0_var_to_corner_level_ctrl1.bits
        .ME_L0_VAR2CORNER_LV5_TH =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV4_L0_VAR2CORNER_LV5_TH;
    pHW_ME_REG->me_me_l0_var_to_corner_level_ctrl2.bits
        .ME_L0_VAR2CORNER_LV4_TH =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV4_L0_VAR2CORNER_LV4_TH;
    pHW_ME_REG->me_me_l0_var_to_corner_level_ctrl2.bits
        .ME_L0_VAR2CORNER_LV3_TH =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV4_L0_VAR2CORNER_LV3_TH;
    pHW_ME_REG->me_me_l0_var_to_corner_level_ctrl2.bits
        .ME_L0_VAR2CORNER_LV2_TH =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV4_L0_VAR2CORNER_LV2_TH;
    pHW_ME_REG->me_me_l0_var_to_corner_level_ctrl2.bits
        .ME_L0_VAR2CORNER_LV1_TH =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV4_L0_VAR2CORNER_LV1_TH;
    pHW_ME_REG->me_me_l0_harris_to_corner_level_ctrl1.bits
        .ME_L0_HARRIS2CORNER_LV7_TH =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV4_L0_HARRIS2CORNER_LV7_TH;
    pHW_ME_REG->me_me_l0_harris_to_corner_level_ctrl1.bits
        .ME_L0_HARRIS2CORNER_LV6_TH =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV4_L0_HARRIS2CORNER_LV6_TH;
    pHW_ME_REG->me_me_l0_harris_to_corner_level_ctrl2.bits
        .ME_L0_HARRIS2CORNER_LV5_TH =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV4_L0_HARRIS2CORNER_LV5_TH;
    pHW_ME_REG->me_me_l0_harris_to_corner_level_ctrl2.bits
        .ME_L0_HARRIS2CORNER_LV4_TH =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV4_L0_HARRIS2CORNER_LV4_TH;
    pHW_ME_REG->me_me_l0_harris_to_corner_level_ctrl3.bits
        .ME_L0_HARRIS2CORNER_LV3_TH =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV4_L0_HARRIS2CORNER_LV3_TH;
    pHW_ME_REG->me_me_l0_harris_to_corner_level_ctrl3.bits
        .ME_L0_HARRIS2CORNER_LV2_TH =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV4_L0_HARRIS2CORNER_LV2_TH;
    pHW_ME_REG->me_me_l0_harris_to_corner_level_ctrl4.bits
        .ME_L0_HARRIS2CORNER_LV1_TH =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV4_L0_HARRIS2CORNER_LV1_TH;
    pHW_ME_REG->me_me_l0_harris_to_corner_level_ctrl5.bits
        .ME_L0_HARRIS2CORNER_EDGE_LV2_TH =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV4_L0_HARRIS2CORNER_EDGE_LV2_TH;
    pHW_ME_REG->me_me_l0_harris_to_corner_level_ctrl5.bits
        .ME_L0_HARRIS2CORNER_EDGE_LV2_LV =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV4_L0_HARRIS2CORNER_EDGE_LV2_LV;
    pHW_ME_REG->me_me_l0_harris_to_corner_level_ctrl6.bits
        .ME_L0_HARRIS2CORNER_EDGE_LV1_TH =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV4_L0_HARRIS2CORNER_EDGE_LV1_TH;
    pHW_ME_REG->me_me_l0_harris_to_corner_level_ctrl6.bits
        .ME_L0_HARRIS2CORNER_EDGE_LV1_LV =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV4_L0_HARRIS2CORNER_EDGE_LV1_LV;

    pHW_ME_REG->me_me_l1_still_strip_ctrl_1.bits.ME_L1_STIL_SAD_THL =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV4_L1_STIL_SAD_THL;
    pHW_ME_REG->me_me_l1_still_strip_ctrl_1.bits.ME_L1_STIL_SAD_STP =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV4_L1_STIL_SAD_STP;
    pHW_ME_REG->me_me_l1_still_strip_ctrl_1.bits.ME_L1_STIL_AC_SAD_THL =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV4_L1_STIL_AC_SAD_THL;
    pHW_ME_REG->me_me_l1_still_strip_ctrl_1.bits.ME_L1_STIL_AC_SAD_STP =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV4_L1_STIL_AC_SAD_STP;
    pHW_ME_REG->me_me_l1_still_strip_ctrl_2.bits.ME_L1_STIL_HARRIS_TH =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV4_L1_STIL_HARRIS_TH;
    pHW_ME_REG->me_me_l1_still_strip_ctrl_2.bits
        .ME_L1_STIL_EDGE_NOISE_TOL_RATIO =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV4_L1_STIL_EDGE_NOISE_TOL_RATIO;
    pHW_ME_REG->me_me_l1_still_strip_ctrl_2.bits.ME_L1_STIL_EDGE_MAX_NOISE_TOL =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV4_L1_STIL_EDGE_MAX_NOISE_TOL;
    pHW_ME_REG->me_me_l1_still_strip_ctrl_3.bits.ME_L1_STIL_CUR_HOR_EDGE_RATIO =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV4_L1_STIL_CUR_HOR_EDGE_RATIO;
    pHW_ME_REG->me_me_l1_still_strip_ctrl_3.bits.ME_L1_STIL_CUR_VER_EDGE_RATIO =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV4_L1_STIL_CUR_VER_EDGE_RATIO;

    pHW_ME_REG->me_me_l1_var_to_corner_level_ctrl1.bits
        .ME_L1_VAR2CORNER_GAIN_LOG2 =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV4_L1_VAR2CORNER_GAIN_LOG2;
    pHW_ME_REG->me_me_l1_var_to_corner_level_ctrl1.bits
        .ME_L1_VAR2CORNER_LV7_TH =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV4_L1_VAR2CORNER_LV7_TH;
    pHW_ME_REG->me_me_l1_var_to_corner_level_ctrl1.bits
        .ME_L1_VAR2CORNER_LV6_TH =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV4_L1_VAR2CORNER_LV6_TH;
    pHW_ME_REG->me_me_l1_var_to_corner_level_ctrl1.bits
        .ME_L1_VAR2CORNER_LV5_TH =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV4_L1_VAR2CORNER_LV5_TH;
    pHW_ME_REG->me_me_l1_var_to_corner_level_ctrl2.bits
        .ME_L1_VAR2CORNER_LV4_TH =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV4_L1_VAR2CORNER_LV4_TH;
    pHW_ME_REG->me_me_l1_var_to_corner_level_ctrl2.bits
        .ME_L1_VAR2CORNER_LV3_TH =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV4_L1_VAR2CORNER_LV3_TH;
    pHW_ME_REG->me_me_l1_var_to_corner_level_ctrl2.bits
        .ME_L1_VAR2CORNER_LV2_TH =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV4_L1_VAR2CORNER_LV2_TH;
    pHW_ME_REG->me_me_l1_var_to_corner_level_ctrl2.bits
        .ME_L1_VAR2CORNER_LV1_TH =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV4_L1_VAR2CORNER_LV1_TH;
    pHW_ME_REG->me_me_l1_harris_to_corner_level_ctrl1.bits
        .ME_L1_HARRIS2CORNER_LV7_TH =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV4_L1_HARRIS2CORNER_LV7_TH;
    pHW_ME_REG->me_me_l1_harris_to_corner_level_ctrl1.bits
        .ME_L1_HARRIS2CORNER_LV6_TH =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV4_L1_HARRIS2CORNER_LV6_TH;
    pHW_ME_REG->me_me_l1_harris_to_corner_level_ctrl2.bits
        .ME_L1_HARRIS2CORNER_LV5_TH =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV4_L1_HARRIS2CORNER_LV5_TH;
    pHW_ME_REG->me_me_l1_harris_to_corner_level_ctrl2.bits
        .ME_L1_HARRIS2CORNER_LV4_TH =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV4_L1_HARRIS2CORNER_LV4_TH;
    pHW_ME_REG->me_me_l1_harris_to_corner_level_ctrl3.bits
        .ME_L1_HARRIS2CORNER_LV3_TH =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV4_L1_HARRIS2CORNER_LV3_TH;
    pHW_ME_REG->me_me_l1_harris_to_corner_level_ctrl3.bits
        .ME_L1_HARRIS2CORNER_LV2_TH =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV4_L1_HARRIS2CORNER_LV2_TH;
    pHW_ME_REG->me_me_l1_harris_to_corner_level_ctrl4.bits
        .ME_L1_HARRIS2CORNER_LV1_TH =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV4_L1_HARRIS2CORNER_LV1_TH;
    pHW_ME_REG->me_me_l1_harris_to_corner_level_ctrl5.bits
        .ME_L1_HARRIS2CORNER_EDGE_LV2_TH =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV4_L1_HARRIS2CORNER_EDGE_LV2_TH;
    pHW_ME_REG->me_me_l1_harris_to_corner_level_ctrl5.bits
        .ME_L1_HARRIS2CORNER_EDGE_LV2_LV =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV4_L1_HARRIS2CORNER_EDGE_LV2_LV;
    pHW_ME_REG->me_me_l1_harris_to_corner_level_ctrl6.bits
        .ME_L1_HARRIS2CORNER_EDGE_LV1_TH =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV4_L1_HARRIS2CORNER_EDGE_LV1_TH;
    pHW_ME_REG->me_me_l1_harris_to_corner_level_ctrl6.bits
        .ME_L1_HARRIS2CORNER_EDGE_LV1_LV =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV4_L1_HARRIS2CORNER_EDGE_LV1_LV;

    pHW_ME_REG->me_me_fmb_param0.bits.ME_FMB_RESP_THL_1 =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV4_FMB_RESP_THL_1;
    pHW_ME_REG->me_me_fmb_param0.bits.ME_FMB_RESP_THL_2 =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV4_FMB_RESP_THL_2;
    pHW_ME_REG->me_me_fmb_param0.bits.ME_FMB_DS16_WEIGHT =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV4_FMB_DS16_WEIGHT;
    pHW_ME_REG->me_me_fmb_param0.bits.ME_FMB_BLK_LVL_THL =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV4_FMB_BLK_LVL_THL;
    pHW_ME_REG->me_me_fmb_param1.bits.ME_FMB_CENSUS_OFST =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV4_FMB_CENSUS_OFST;
    pHW_ME_REG->me_me_fmb_param1.bits.ME_FMB_CENSUS_THL =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV4_FMB_CENSUS_THL;
    pHW_ME_REG->me_me_fmb_param1.bits.ME_FMB_RESP_GAIN =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV4_FMB_RESP_GAIN;
    pHW_ME_REG->me_me_fmb_param1.bits.ME_FMB_RESP_SHIFT =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV4_FMB_RESP_SHIFT;
}

void update_tcy_dep_reg_lv5(ISP_HW_ME_T* pHW_ME_REG,
    const isp_fwmecfgbs_Param* pNVRAM_FW_ME_CFG_BS) {
    pHW_ME_REG->me_me_l0_still_strip_ctrl_1.bits.ME_L0_STIL_SAD_THL =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV5_L0_STIL_SAD_THL;
    pHW_ME_REG->me_me_l0_still_strip_ctrl_1.bits.ME_L0_STIL_SAD_STP =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV5_L0_STIL_SAD_STP;
    pHW_ME_REG->me_me_l0_still_strip_ctrl_1.bits.ME_L0_STIL_AC_SAD_THL =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV5_L0_STIL_AC_SAD_THL;
    pHW_ME_REG->me_me_l0_still_strip_ctrl_1.bits.ME_L0_STIL_AC_SAD_STP =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV5_L0_STIL_AC_SAD_STP;
    pHW_ME_REG->me_me_l0_still_strip_ctrl_2.bits.ME_L0_STIL_HARRIS_TH =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV5_L0_STIL_HARRIS_TH;
    pHW_ME_REG->me_me_l0_still_strip_ctrl_2.bits
        .ME_L0_STIL_EDGE_NOISE_TOL_RATIO =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV5_L0_STIL_EDGE_NOISE_TOL_RATIO;
    pHW_ME_REG->me_me_l0_still_strip_ctrl_2.bits.ME_L0_STIL_EDGE_MAX_NOISE_TOL =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV5_L0_STIL_EDGE_MAX_NOISE_TOL;
    pHW_ME_REG->me_me_l0_still_strip_ctrl_3.bits.ME_L0_STIL_CUR_HOR_EDGE_RATIO =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV5_L0_STIL_CUR_HOR_EDGE_RATIO;
    pHW_ME_REG->me_me_l0_still_strip_ctrl_3.bits.ME_L0_STIL_CUR_VER_EDGE_RATIO =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV5_L0_STIL_CUR_VER_EDGE_RATIO;

    pHW_ME_REG->me_me_l0_var_to_corner_level_ctrl1.bits
        .ME_L0_VAR2CORNER_GAIN_LOG2 =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV5_L0_VAR2CORNER_GAIN_LOG2;
    pHW_ME_REG->me_me_l0_var_to_corner_level_ctrl1.bits
        .ME_L0_VAR2CORNER_LV7_TH =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV5_L0_VAR2CORNER_LV7_TH;
    pHW_ME_REG->me_me_l0_var_to_corner_level_ctrl1.bits
        .ME_L0_VAR2CORNER_LV6_TH =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV5_L0_VAR2CORNER_LV6_TH;
    pHW_ME_REG->me_me_l0_var_to_corner_level_ctrl1.bits
        .ME_L0_VAR2CORNER_LV5_TH =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV5_L0_VAR2CORNER_LV5_TH;
    pHW_ME_REG->me_me_l0_var_to_corner_level_ctrl2.bits
        .ME_L0_VAR2CORNER_LV4_TH =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV5_L0_VAR2CORNER_LV4_TH;
    pHW_ME_REG->me_me_l0_var_to_corner_level_ctrl2.bits
        .ME_L0_VAR2CORNER_LV3_TH =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV5_L0_VAR2CORNER_LV3_TH;
    pHW_ME_REG->me_me_l0_var_to_corner_level_ctrl2.bits
        .ME_L0_VAR2CORNER_LV2_TH =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV5_L0_VAR2CORNER_LV2_TH;
    pHW_ME_REG->me_me_l0_var_to_corner_level_ctrl2.bits
        .ME_L0_VAR2CORNER_LV1_TH =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV5_L0_VAR2CORNER_LV1_TH;
    pHW_ME_REG->me_me_l0_harris_to_corner_level_ctrl1.bits
        .ME_L0_HARRIS2CORNER_LV7_TH =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV5_L0_HARRIS2CORNER_LV7_TH;
    pHW_ME_REG->me_me_l0_harris_to_corner_level_ctrl1.bits
        .ME_L0_HARRIS2CORNER_LV6_TH =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV5_L0_HARRIS2CORNER_LV6_TH;
    pHW_ME_REG->me_me_l0_harris_to_corner_level_ctrl2.bits
        .ME_L0_HARRIS2CORNER_LV5_TH =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV5_L0_HARRIS2CORNER_LV5_TH;
    pHW_ME_REG->me_me_l0_harris_to_corner_level_ctrl2.bits
        .ME_L0_HARRIS2CORNER_LV4_TH =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV5_L0_HARRIS2CORNER_LV4_TH;
    pHW_ME_REG->me_me_l0_harris_to_corner_level_ctrl3.bits
        .ME_L0_HARRIS2CORNER_LV3_TH =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV5_L0_HARRIS2CORNER_LV3_TH;
    pHW_ME_REG->me_me_l0_harris_to_corner_level_ctrl3.bits
        .ME_L0_HARRIS2CORNER_LV2_TH =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV5_L0_HARRIS2CORNER_LV2_TH;
    pHW_ME_REG->me_me_l0_harris_to_corner_level_ctrl4.bits
        .ME_L0_HARRIS2CORNER_LV1_TH =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV5_L0_HARRIS2CORNER_LV1_TH;
    pHW_ME_REG->me_me_l0_harris_to_corner_level_ctrl5.bits
        .ME_L0_HARRIS2CORNER_EDGE_LV2_TH =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV5_L0_HARRIS2CORNER_EDGE_LV2_TH;
    pHW_ME_REG->me_me_l0_harris_to_corner_level_ctrl5.bits
        .ME_L0_HARRIS2CORNER_EDGE_LV2_LV =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV5_L0_HARRIS2CORNER_EDGE_LV2_LV;
    pHW_ME_REG->me_me_l0_harris_to_corner_level_ctrl6.bits
        .ME_L0_HARRIS2CORNER_EDGE_LV1_TH =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV5_L0_HARRIS2CORNER_EDGE_LV1_TH;
    pHW_ME_REG->me_me_l0_harris_to_corner_level_ctrl6.bits
        .ME_L0_HARRIS2CORNER_EDGE_LV1_LV =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV5_L0_HARRIS2CORNER_EDGE_LV1_LV;

    pHW_ME_REG->me_me_l1_still_strip_ctrl_1.bits.ME_L1_STIL_SAD_THL =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV5_L1_STIL_SAD_THL;
    pHW_ME_REG->me_me_l1_still_strip_ctrl_1.bits.ME_L1_STIL_SAD_STP =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV5_L1_STIL_SAD_STP;
    pHW_ME_REG->me_me_l1_still_strip_ctrl_1.bits.ME_L1_STIL_AC_SAD_THL =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV5_L1_STIL_AC_SAD_THL;
    pHW_ME_REG->me_me_l1_still_strip_ctrl_1.bits.ME_L1_STIL_AC_SAD_STP =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV5_L1_STIL_AC_SAD_STP;
    pHW_ME_REG->me_me_l1_still_strip_ctrl_2.bits.ME_L1_STIL_HARRIS_TH =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV5_L1_STIL_HARRIS_TH;
    pHW_ME_REG->me_me_l1_still_strip_ctrl_2.bits
        .ME_L1_STIL_EDGE_NOISE_TOL_RATIO =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV5_L1_STIL_EDGE_NOISE_TOL_RATIO;
    pHW_ME_REG->me_me_l1_still_strip_ctrl_2.bits.ME_L1_STIL_EDGE_MAX_NOISE_TOL =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV5_L1_STIL_EDGE_MAX_NOISE_TOL;
    pHW_ME_REG->me_me_l1_still_strip_ctrl_3.bits.ME_L1_STIL_CUR_HOR_EDGE_RATIO =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV5_L1_STIL_CUR_HOR_EDGE_RATIO;
    pHW_ME_REG->me_me_l1_still_strip_ctrl_3.bits.ME_L1_STIL_CUR_VER_EDGE_RATIO =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV5_L1_STIL_CUR_VER_EDGE_RATIO;

    pHW_ME_REG->me_me_l1_var_to_corner_level_ctrl1.bits
        .ME_L1_VAR2CORNER_GAIN_LOG2 =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV5_L1_VAR2CORNER_GAIN_LOG2;
    pHW_ME_REG->me_me_l1_var_to_corner_level_ctrl1.bits
        .ME_L1_VAR2CORNER_LV7_TH =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV5_L1_VAR2CORNER_LV7_TH;
    pHW_ME_REG->me_me_l1_var_to_corner_level_ctrl1.bits
        .ME_L1_VAR2CORNER_LV6_TH =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV5_L1_VAR2CORNER_LV6_TH;
    pHW_ME_REG->me_me_l1_var_to_corner_level_ctrl1.bits
        .ME_L1_VAR2CORNER_LV5_TH =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV5_L1_VAR2CORNER_LV5_TH;
    pHW_ME_REG->me_me_l1_var_to_corner_level_ctrl2.bits
        .ME_L1_VAR2CORNER_LV4_TH =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV5_L1_VAR2CORNER_LV4_TH;
    pHW_ME_REG->me_me_l1_var_to_corner_level_ctrl2.bits
        .ME_L1_VAR2CORNER_LV3_TH =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV5_L1_VAR2CORNER_LV3_TH;
    pHW_ME_REG->me_me_l1_var_to_corner_level_ctrl2.bits
        .ME_L1_VAR2CORNER_LV2_TH =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV5_L1_VAR2CORNER_LV2_TH;
    pHW_ME_REG->me_me_l1_var_to_corner_level_ctrl2.bits
        .ME_L1_VAR2CORNER_LV1_TH =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV5_L1_VAR2CORNER_LV1_TH;
    pHW_ME_REG->me_me_l1_harris_to_corner_level_ctrl1.bits
        .ME_L1_HARRIS2CORNER_LV7_TH =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV5_L1_HARRIS2CORNER_LV7_TH;
    pHW_ME_REG->me_me_l1_harris_to_corner_level_ctrl1.bits
        .ME_L1_HARRIS2CORNER_LV6_TH =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV5_L1_HARRIS2CORNER_LV6_TH;
    pHW_ME_REG->me_me_l1_harris_to_corner_level_ctrl2.bits
        .ME_L1_HARRIS2CORNER_LV5_TH =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV5_L1_HARRIS2CORNER_LV5_TH;
    pHW_ME_REG->me_me_l1_harris_to_corner_level_ctrl2.bits
        .ME_L1_HARRIS2CORNER_LV4_TH =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV5_L1_HARRIS2CORNER_LV4_TH;
    pHW_ME_REG->me_me_l1_harris_to_corner_level_ctrl3.bits
        .ME_L1_HARRIS2CORNER_LV3_TH =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV5_L1_HARRIS2CORNER_LV3_TH;
    pHW_ME_REG->me_me_l1_harris_to_corner_level_ctrl3.bits
        .ME_L1_HARRIS2CORNER_LV2_TH =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV5_L1_HARRIS2CORNER_LV2_TH;
    pHW_ME_REG->me_me_l1_harris_to_corner_level_ctrl4.bits
        .ME_L1_HARRIS2CORNER_LV1_TH =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV5_L1_HARRIS2CORNER_LV1_TH;
    pHW_ME_REG->me_me_l1_harris_to_corner_level_ctrl5.bits
        .ME_L1_HARRIS2CORNER_EDGE_LV2_TH =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV5_L1_HARRIS2CORNER_EDGE_LV2_TH;
    pHW_ME_REG->me_me_l1_harris_to_corner_level_ctrl5.bits
        .ME_L1_HARRIS2CORNER_EDGE_LV2_LV =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV5_L1_HARRIS2CORNER_EDGE_LV2_LV;
    pHW_ME_REG->me_me_l1_harris_to_corner_level_ctrl6.bits
        .ME_L1_HARRIS2CORNER_EDGE_LV1_TH =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV5_L1_HARRIS2CORNER_EDGE_LV1_TH;
    pHW_ME_REG->me_me_l1_harris_to_corner_level_ctrl6.bits
        .ME_L1_HARRIS2CORNER_EDGE_LV1_LV =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV5_L1_HARRIS2CORNER_EDGE_LV1_LV;

    pHW_ME_REG->me_me_fmb_param0.bits.ME_FMB_RESP_THL_1 =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV5_FMB_RESP_THL_1;
    pHW_ME_REG->me_me_fmb_param0.bits.ME_FMB_RESP_THL_2 =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV5_FMB_RESP_THL_2;
    pHW_ME_REG->me_me_fmb_param0.bits.ME_FMB_DS16_WEIGHT =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV5_FMB_DS16_WEIGHT;
    pHW_ME_REG->me_me_fmb_param0.bits.ME_FMB_BLK_LVL_THL =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV5_FMB_BLK_LVL_THL;
    pHW_ME_REG->me_me_fmb_param1.bits.ME_FMB_CENSUS_OFST =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV5_FMB_CENSUS_OFST;
    pHW_ME_REG->me_me_fmb_param1.bits.ME_FMB_CENSUS_THL =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV5_FMB_CENSUS_THL;
    pHW_ME_REG->me_me_fmb_param1.bits.ME_FMB_RESP_GAIN =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV5_FMB_RESP_GAIN;
    pHW_ME_REG->me_me_fmb_param1.bits.ME_FMB_RESP_SHIFT =
        pNVRAM_FW_ME_CFG_BS->ME_TCY_STR_LV5_FMB_RESP_SHIFT;
}

void update_tcy_dep_reg(ISP_HW_ME_T* pHW_ME_REG,
                        const isp_fwmecfgbs_Param* pNVRAM_FW_ME_CFG_BS,
                        int tcy_strength) {
    if (tcy_strength <= 384) {
        update_tcy_dep_reg_lv1(pHW_ME_REG, pNVRAM_FW_ME_CFG_BS);
    } else if (tcy_strength <= 512) {
        update_tcy_dep_reg_lv2(pHW_ME_REG, pNVRAM_FW_ME_CFG_BS);
    } else if (tcy_strength <= 1280) {
        update_tcy_dep_reg_lv3(pHW_ME_REG, pNVRAM_FW_ME_CFG_BS);
    } else if (tcy_strength <= 2560) {
        update_tcy_dep_reg_lv4(pHW_ME_REG, pNVRAM_FW_ME_CFG_BS);
    } else {
        update_tcy_dep_reg_lv5(pHW_ME_REG, pNVRAM_FW_ME_CFG_BS);
    }
}

void fw_me_adb(ISP_HW_ME_T* pHW_ME_REG,
    const isp_fwmecfgbi_Param* const pNVRAM_FW_ME_CFG_BI,
    const isp_fwmecfgbs_Param* const pNVRAM_FW_ME_CFG_BS) {

    int dbg_en, force_zero_mv, force_mmg_mv, force_conf, color_set;
    int temp;

    // Assign default values for partial HWME control registers in FW_ME.
    pHW_ME_REG->me_ink_ctrl.bits.ME_INK_EN  = 0;
    pHW_ME_REG->me_ink_ctrl.bits.ME_INK_SEL = 0;
    pHW_ME_REG->me_ink_mask.bits.ME_CR_MASK = 0;
    pHW_ME_REG->me_ink_mask.bits.ME_CB_MASK = 0;
    pHW_ME_REG->me_ink_color0.bits.ME_INK_CB0 = 0;
    pHW_ME_REG->me_ink_color0.bits.ME_INK_CB1 = 0;
    pHW_ME_REG->me_ink_color1.bits.ME_INK_CB2 = 0;
    pHW_ME_REG->me_ink_color1.bits.ME_INK_CB3 = 0;
    pHW_ME_REG->me_ink_color2.bits.ME_INK_CR0 = 0;
    pHW_ME_REG->me_ink_color2.bits.ME_INK_CR1 = 0;
    pHW_ME_REG->me_ink_color3.bits.ME_INK_CR2 = 0;
    pHW_ME_REG->me_ink_color3.bits.ME_INK_CR3 = 0;
    pHW_ME_REG->me_ink_mv_0.bits.ME_INK_SCAN_CNT = 0;
    pHW_ME_REG->me_ink_mv_0.bits.ME_INK_MVX_OFST = 0;
    pHW_ME_REG->me_ink_mv_0.bits.ME_INK_MVY_OFST = 0;
    pHW_ME_REG->me_ink_mv_1.bits.ME_INK_MVX_THLZ = 64;
    pHW_ME_REG->me_ink_mv_1.bits.ME_INK_MVX_THLE = 128;
    pHW_ME_REG->me_ink_mv_1.bits.ME_INK_MVY_THLZ = 16;
    pHW_ME_REG->me_ink_mv_1.bits.ME_INK_MVY_THLE = 32;

    pHW_ME_REG->me_me_force_mv_1.bits.ME_L0_FORCE_MV_EN   = 0;
    pHW_ME_REG->me_me_force_mv_1.bits.ME_L0_FORCE_MV_MODE = 0;
    pHW_ME_REG->me_me_force_mv_1.bits.ME_L0_FORCE_MV_X    = 0;
    pHW_ME_REG->me_me_force_mv_1.bits.ME_L0_FORCE_MV_Y    = 0;
    pHW_ME_REG->me_me_force_mv_2.bits.ME_L1_FORCE_MV_EN   = 0;
    pHW_ME_REG->me_me_force_mv_2.bits.ME_L1_FORCE_MV_MODE = 0;
    pHW_ME_REG->me_me_force_mv_2.bits.ME_L1_FORCE_MV_X    = 0;
    pHW_ME_REG->me_me_force_mv_2.bits.ME_L1_FORCE_MV_Y    = 0;

    dbg_en = 0; /* For Alg. OA simulation */

    // Enable HWME adb command.
    ::getPropInt("vendor.debug.hwme.dbg_en", &dbg_en, 0);

    if (dbg_en) {
        // Get adb commands and overwrite HWME registers.
        ::getPropInt("vendor.debug.hwme.force_zero_mv", &force_zero_mv, 0);
        ::getPropInt("vendor.debug.hwme.force_mmg_mv", &force_mmg_mv, 0);
        ::getPropInt("vendor.debug.hwme.force_conf_en", &force_conf, 0);

        // MMG always disable.
        ::getPropInt("vendor.debug.hwme.mmg_glb_conf_thd", &temp,
            pNVRAM_FW_ME_CFG_BI->ME_MMG_GLB_CONF_THD);
        pHW_ME_REG->me_me_mmg_rst1.bits.ME_MMG_GLB_CONF_THD =
            FW_ME_CLIP(temp, 0, 256);

        // Enable MVS mv penalty.
        ::getPropInt("vendor.debug.hwme.mv_penalty_en", &temp,
            pNVRAM_FW_ME_CFG_BI->ME_MV_PNLTY_EN);
        pHW_ME_REG->me_me_curr_blk_candidate_ctrl.bits.ME_MV_PNLTY_EN =
            FW_ME_CLIP(temp, 0, 1);

        // Set MVS L0 mv penalty selection.
        ::getPropInt("vendor.debug.hwme.L0_mv_penalty_selection", &temp,
           pNVRAM_FW_ME_CFG_BI->ME_L0_MVPNLTY_SEL);
        pHW_ME_REG->me_me_l0_mv_pnlty_ctrl.bits.ME_L0_MVPNLTY_SEL =
            FW_ME_CLIP(temp, 0, 7);

        // Set MVS L1 mv penalty selection.
        ::getPropInt("vendor.debug.hwme.L1_mv_penalty_selection", &temp,
           pNVRAM_FW_ME_CFG_BI->ME_L1_MVPNLTY_SEL);
        pHW_ME_REG->me_me_l1_mv_pnlty_ctrl.bits.ME_L1_MVPNLTY_SEL =
            FW_ME_CLIP(temp, 0, 7);

        // Set MVS L0 penalty gain.
        ::getPropInt("vendor.debug.hwme.L0_penalty_gain", &temp,
          pNVRAM_FW_ME_CFG_BI->ME_L0_PNLTY_GAIN);
        pHW_ME_REG->me_me_l0_curr_blk_ctrl_2.bits.ME_L0_PNLTY_GAIN =
            FW_ME_CLIP(temp, 0, 63);

        // Set MVS L1 penalty gain.
        ::getPropInt("vendor.debug.hwme.L1_penalty_gain", &temp,
          pNVRAM_FW_ME_CFG_BI->ME_L1_PNLTY_GAIN);
        pHW_ME_REG->me_me_l1_curr_blk_ctrl_2.bits.ME_L1_PNLTY_GAIN =
            FW_ME_CLIP(temp, 0, 63);

        // Set MMG mv penalty gain.
        ::getPropInt("vendor.debug.hwme.mmg_penalty_gain", &temp,
            pNVRAM_FW_ME_CFG_BI->ME_MMG_MV_PNLTY_GAIN);
        pHW_ME_REG->me_me_mmg_rst0.bits.ME_MMG_MV_PNLTY_GAIN =
            FW_ME_CLIP(temp, 0, 63);

        // Force MVS L0 mv.
        ::getPropInt("vendor.debug.hwme.L0_force_mv_en", &temp, 0);
        pHW_ME_REG->me_me_force_mv_1.bits.ME_L0_FORCE_MV_EN =
            FW_ME_CLIP(temp, 0, 1);
        ::getPropInt("vendor.debug.hwme.L0_force_mv_mode", &temp, 0);
        pHW_ME_REG->me_me_force_mv_1.bits.ME_L0_FORCE_MV_MODE =
            FW_ME_CLIP(temp, 0, 1);
        ::getPropInt("vendor.debug.hwme.L0_force_mvx", &temp, 0);
        pHW_ME_REG->me_me_force_mv_1.bits.ME_L0_FORCE_MV_X =
            FW_ME_CLIP(temp, -1024, 1023);
        ::getPropInt("vendor.debug.hwme.L0_force_mvy", &temp, 0);
        pHW_ME_REG->me_me_force_mv_1.bits.ME_L0_FORCE_MV_Y =
            FW_ME_CLIP(temp, -256, 255);

        // Force MVS L1 mv.
        ::getPropInt("vendor.debug.hwme.L1_force_mv_en", &temp, 0);
        pHW_ME_REG->me_me_force_mv_2.bits.ME_L1_FORCE_MV_EN =
            FW_ME_CLIP(temp, 0, 1);
        ::getPropInt("vendor.debug.hwme.L1_force_mv_mode", &temp, 0);
        pHW_ME_REG->me_me_force_mv_2.bits.ME_L1_FORCE_MV_MODE =
            FW_ME_CLIP(temp, 0, 1);
        ::getPropInt("vendor.debug.hwme.L1_force_mvx", &temp, 0);
        pHW_ME_REG->me_me_force_mv_2.bits.ME_L1_FORCE_MV_X =
            FW_ME_CLIP(temp, -256, 255);
        ::getPropInt("vendor.debug.hwme.L1_force_mvy", &temp, 0);
        pHW_ME_REG->me_me_force_mv_2.bits.ME_L1_FORCE_MV_Y =
            FW_ME_CLIP(temp, -64, 63);

        // Set MVS L0 search range.
        ::getPropInt("vendor.debug.hwme.L0_search_range_h", &temp,
            pNVRAM_FW_ME_CFG_BI->ME_L0_HOR_SRCH_RNG);
        pHW_ME_REG->me_me_search_range.bits.ME_L0_HOR_SRCH_RNG =
            FW_ME_CLIP(temp, 0, 64);
        ::getPropInt("vendor.debug.hwme.L0_search_range_v", &temp,
            pNVRAM_FW_ME_CFG_BI->ME_L0_VER_SRCH_RNG);
        pHW_ME_REG->me_me_search_range.bits.ME_L0_VER_SRCH_RNG =
            FW_ME_CLIP(temp, 0, 16);

        // Set MVS L1 search range.
        ::getPropInt("vendor.debug.hwme.L1_search_range_h", &temp,
            pNVRAM_FW_ME_CFG_BI->ME_L1_HOR_SRCH_RNG);
        pHW_ME_REG->me_me_search_range.bits.ME_L1_HOR_SRCH_RNG =
            FW_ME_CLIP(temp, 0, 16);
        ::getPropInt("vendor.debug.hwme.L1_search_range_v", &temp,
            pNVRAM_FW_ME_CFG_BI->ME_L1_VER_SRCH_RNG);
        pHW_ME_REG->me_me_search_range.bits.ME_L1_VER_SRCH_RNG =
            FW_ME_CLIP(temp, 0, 4);

        // Force matching cost blending weight.
        ::getPropInt("vendor.debug.hwme.force_SAD_weight_en", &temp,
            pNVRAM_FW_ME_CFG_BS->ME_SAD_BLENDING_FORCE_MODE);
        pHW_ME_REG->me_me_curr_blk_cost_ctrl_2.bits
            .ME_SAD_BLENDING_FORCE_MODE = FW_ME_CLIP(temp, 0, 1);
        ::getPropInt("vendor.debug.hwme.force_SAD_weight", &temp,
            pNVRAM_FW_ME_CFG_BS->ME_SAD_BLENDING_FORCE_WT);
        pHW_ME_REG->me_me_curr_blk_cost_ctrl_2.bits.ME_SAD_BLENDING_FORCE_WT =
            FW_ME_CLIP(temp, 0, 8);

        // Enable MVS zero candidate.
        ::getPropInt("vendor.debug.hwme.zero_cand_en", &temp,
            pNVRAM_FW_ME_CFG_BI->ME_ZERO_CANDIDATE_EN);
        pHW_ME_REG->me_me_curr_blk_candidate_ctrl.bits.ME_ZERO_CANDIDATE_EN =
            FW_ME_CLIP(temp, 0, 1);

        // Enable MVS average candidate.
        ::getPropInt("vendor.debug.hwme.avge_cand_en", &temp,
            pNVRAM_FW_ME_CFG_BI->ME_AVGE_CANDIDATE_EN);
        pHW_ME_REG->me_me_curr_blk_candidate_ctrl.bits.ME_AVGE_CANDIDATE_EN =
            FW_ME_CLIP(temp, 0, 1);

        // Enable MVS hierarchical candidate.
        ::getPropInt("vendor.debug.hwme.hier_cand_en", &temp,
            pNVRAM_FW_ME_CFG_BI->ME_HIER_CANDIDATE_EN);
        pHW_ME_REG->me_me_curr_blk_candidate_ctrl.bits.ME_HIER_CANDIDATE_EN =
            FW_ME_CLIP(temp, 0, 1);

        // Enable MVS adaptive zero candidate.
        ::getPropInt("vendor.debug.hwme.zero_cand_adaptive_en", &temp,
            pNVRAM_FW_ME_CFG_BI->ME_ADAPTIVE_ZERO_PNLTY_EN);
        pHW_ME_REG->me_me_curr_blk_candidate_ctrl.bits
            .ME_ADAPTIVE_ZERO_PNLTY_EN = FW_ME_CLIP(temp, 0, 1);

        // Enable MVS adaptive average candidate.
        ::getPropInt("vendor.debug.hwme.avge_cand_adaptive_en", &temp,
            pNVRAM_FW_ME_CFG_BI->ME_ADAPTIVE_AVGE_PNLTY_EN);
        pHW_ME_REG->me_me_curr_blk_candidate_ctrl.bits
            .ME_ADAPTIVE_AVGE_PNLTY_EN = FW_ME_CLIP(temp, 0, 1);

        // Enable MVS adaptive temporal candidate.
        ::getPropInt("vendor.debug.hwme.temp_cand_adaptive_en", &temp,
            pNVRAM_FW_ME_CFG_BI->ME_ADAPTIVE_TEMP_PNLTY_EN);
        pHW_ME_REG->me_me_curr_blk_candidate_ctrl.bits
            .ME_ADAPTIVE_TEMP_PNLTY_EN = FW_ME_CLIP(temp, 0, 1);

        // Enable MVS adaptive random candidate.
        ::getPropInt("vendor.debug.hwme.rand_cand_adaptive_en", &temp,
            pNVRAM_FW_ME_CFG_BI->ME_ADAPTIVE_RAND_PNLTY_EN);
        pHW_ME_REG->me_me_curr_blk_candidate_ctrl.bits
            .ME_ADAPTIVE_RAND_PNLTY_EN = FW_ME_CLIP(temp, 0, 1);

        // Enable MVS adaptive hierarchical candidate.
        ::getPropInt("vendor.debug.hwme.hier_cand_adaptive_en", &temp,
            pNVRAM_FW_ME_CFG_BI->ME_ADAPTIVE_HIER_PNLTY_EN);
        pHW_ME_REG->me_me_curr_blk_candidate_ctrl.bits
            .ME_ADAPTIVE_HIER_PNLTY_EN = FW_ME_CLIP(temp, 0, 1);

        // Enable MVS mv blending with filter mv.
        ::getPropInt("vendor.debug.hwme.fnl_mv_flt_en", &temp,
            pNVRAM_FW_ME_CFG_BI->ME_FNL_MV_FLT_EN);
        pHW_ME_REG->me_top.bits.ME_FNL_MV_FLT_EN = FW_ME_CLIP(temp, 0, 1);

        // Enable MVP confidence 5x5 low-pass filter.
        ::getPropInt("vendor.debug.hwme.conf_lpf_bypass", &temp,
            pNVRAM_FW_ME_CFG_BI->ME_CONF_LPF_BYPASS);
        pHW_ME_REG->me_conf_ctrl.bits.ME_CONF_LPF_BYPASS =
            FW_ME_CLIP(temp, 0, 1);

        // Enable MVP confidence dilation filter.
        ::getPropInt("vendor.debug.hwme.conf_dlt_bypass", &temp,
            pNVRAM_FW_ME_CFG_BI->ME_CONF_DLT_BYPASS);
        pHW_ME_REG->me_conf_ctrl.bits.ME_CONF_DLT_BYPASS =
            FW_ME_CLIP(temp, 0, 1);

        // Enable MVP confidence outlier removal.
        ::getPropInt("vendor.debug.hwme.conf_rm_otl_bypass", &temp,
            pNVRAM_FW_ME_CFG_BI->ME_CONF_RM_OTL_BYPASS);
        pHW_ME_REG->me_conf_ctrl.bits.ME_CONF_RM_OTL_BYPASS =
            FW_ME_CLIP(temp, 0, 1);

        // Enable MVP confidence mv filter index.
        ::getPropInt("vendor.debug.hwme.conf_mv_flt_idx_en", &temp,
            pNVRAM_FW_ME_CFG_BI->ME_CONF_MV_FLT_EN);
        pHW_ME_REG->me_conf_ctrl.bits.ME_CONF_MV_FLT_EN =
            FW_ME_CLIP(temp, 0, 1);

        // Enable MVP confidence mv index.
        ::getPropInt("vendor.debug.hwme.conf_mv_idx_en", &temp,
            pNVRAM_FW_ME_CFG_BI->ME_CONF_MV_EN);
        pHW_ME_REG->me_conf_ctrl.bits.ME_CONF_MV_EN = FW_ME_CLIP(temp, 0, 1);

        // Enable MVP confidence mv edge index.
        ::getPropInt("vendor.debug.hwme.conf_mv_edge_idx_en", &temp,
            pNVRAM_FW_ME_CFG_BI->ME_CONF_MV_EDGE_EN);
        pHW_ME_REG->me_conf_ctrl.bits.ME_CONF_MV_EDGE_EN =
            FW_ME_CLIP(temp, 0, 1);

        // Enable MVP confidence harris index.
        ::getPropInt("vendor.debug.hwme.conf_harris_idx_en", &temp,
            pNVRAM_FW_ME_CFG_BI->ME_CONF_HARRIS_EN);
        pHW_ME_REG->me_conf_ctrl.bits.ME_CONF_HARRIS_EN =
            FW_ME_CLIP(temp, 0, 1);

        // Enable MVP confidence sad index.
        ::getPropInt("vendor.debug.hwme.conf_sad_idx_en", &temp,
            pNVRAM_FW_ME_CFG_BI->ME_CONF_SAD_EN);
        pHW_ME_REG->me_conf_ctrl.bits.ME_CONF_SAD_EN = FW_ME_CLIP(temp, 0, 1);

        if (force_zero_mv) {
            // Force final output mv = zero.
            pHW_ME_REG->me_me_gmm_param0.bits.ME_GMM_EN = 1;
            pHW_ME_REG->me_me_gmm_param0.bits.ME_GMM_TRANSLATION_BLEND_EN = 1;
            pHW_ME_REG->me_me_gmm_param1.bits.ME_GMM_TRANSLATION_MVX = 0;
            pHW_ME_REG->me_me_gmm_param1.bits.ME_GMM_TRANSLATION_MVY = 0;
            pHW_ME_REG->me_me_gmm_param2.bits
                .ME_GMM_TRANSLATION_BLEND_WEIGHT = 256;
            pHW_ME_REG->me_me_gmm_param2.bits.ME_GMM_BLENDING_WEIGHT = 256;
        } else if (force_mmg_mv) {
            // Force final output mv = mmg mv.
            pHW_ME_REG->me_me_gmm_param0.bits.ME_GMM_EN = 1;
            pHW_ME_REG->me_me_gmm_param0.bits.ME_GMM_TRANSLATION_BLEND_EN = 1;
            pHW_ME_REG->me_me_gmm_param1.bits.ME_GMM_TRANSLATION_MVX = 0;
            pHW_ME_REG->me_me_gmm_param1.bits.ME_GMM_TRANSLATION_MVY = 0;
            pHW_ME_REG->me_me_gmm_param2.bits
                .ME_GMM_TRANSLATION_BLEND_WEIGHT = 0;
            pHW_ME_REG->me_me_gmm_param2.bits.ME_GMM_BLENDING_WEIGHT = 256;
        }

        if (force_conf) {
            // Force confidence value.
            ::getPropInt("vendor.debug.hwme.force_conf", &temp, 0);
            pHW_ME_REG->me_conf_ctrl.bits.ME_CONF_FORCE_EN  = 1;
            pHW_ME_REG->me_conf_ctrl.bits.ME_CONF_FORCE_VAL =
                FW_ME_CLIP(temp, 0, 255);
        }

        // Enable HWME debug ink.
        ::getPropInt("vendor.debug.hwme.ink_en", &temp, 0);
        pHW_ME_REG->me_ink_ctrl.bits.ME_INK_EN = FW_ME_CLIP(temp, 0, 1);
        ::getPropInt("vendor.debug.hwme.ink_sel", &temp, 0);
        pHW_ME_REG->me_ink_ctrl.bits.ME_INK_SEL = FW_ME_CLIP(temp, 0, 255);
        ::getPropInt("vendor.debug.hwme.ink_scan_cnt", &temp, 0);
        pHW_ME_REG->me_ink_mv_0.bits.ME_INK_SCAN_CNT = FW_ME_CLIP(temp, 0, 7);
        // Set debug ink color set.
        ::getPropInt("vendor.debug.hwme.color_set", &temp, 0);
        color_set = FW_ME_CLIP(temp, 0, 4);
        switch (color_set) {
            case 1:  // MV 16 color
                pHW_ME_REG->me_ink_color0.bits.ME_INK_CB0 = 0x3210;
                pHW_ME_REG->me_ink_color0.bits.ME_INK_CB1 = 0x7654;
                pHW_ME_REG->me_ink_color1.bits.ME_INK_CB2 = 0xba98;
                pHW_ME_REG->me_ink_color1.bits.ME_INK_CB3 = 0xfedc;
                pHW_ME_REG->me_ink_color2.bits.ME_INK_CR0 = 0x3210;
                pHW_ME_REG->me_ink_color2.bits.ME_INK_CR1 = 0x7654;
                pHW_ME_REG->me_ink_color3.bits.ME_INK_CR2 = 0xba98;
                pHW_ME_REG->me_ink_color3.bits.ME_INK_CR3 = 0xfedc;
                break;
            case 2:  // MVS 12 color
                pHW_ME_REG->me_ink_color0.bits.ME_INK_CB0 = 0xaaf8;
                pHW_ME_REG->me_ink_color0.bits.ME_INK_CB1 = 0x2055;
                pHW_ME_REG->me_ink_color1.bits.ME_INK_CB2 = 0x65dd;
                pHW_ME_REG->me_ink_color1.bits.ME_INK_CB3 = 0x6666;
                pHW_ME_REG->me_ink_color2.bits.ME_INK_CR0 = 0x0568;
                pHW_ME_REG->me_ink_color2.bits.ME_INK_CR1 = 0xc975;
                pHW_ME_REG->me_ink_color3.bits.ME_INK_CR2 = 0xbfae;
                pHW_ME_REG->me_ink_color3.bits.ME_INK_CR3 = 0xbbbb;
                break;
            case 3:  // MVP 11 color
                pHW_ME_REG->me_ink_color0.bits.ME_INK_CB0 = 0x5aa8;
                pHW_ME_REG->me_ink_color0.bits.ME_INK_CB1 = 0x6205;
                pHW_ME_REG->me_ink_color1.bits.ME_INK_CB2 = 0xddd5;
                pHW_ME_REG->me_ink_color1.bits.ME_INK_CB3 = 0xdddd;
                pHW_ME_REG->me_ink_color2.bits.ME_INK_CR0 = 0x5058;
                pHW_ME_REG->me_ink_color2.bits.ME_INK_CR1 = 0xbc97;
                pHW_ME_REG->me_ink_color3.bits.ME_INK_CR2 = 0xaaef;
                pHW_ME_REG->me_ink_color3.bits.ME_INK_CR3 = 0xaaaa;
                break;
            case 4:  // MVP 11 color2
                pHW_ME_REG->me_ink_color0.bits.ME_INK_CB0 = 0x265d;
                pHW_ME_REG->me_ink_color0.bits.ME_INK_CB1 = 0xa550;
                pHW_ME_REG->me_ink_color1.bits.ME_INK_CB2 = 0x88ac;
                pHW_ME_REG->me_ink_color1.bits.ME_INK_CB3 = 0x8888;
                pHW_ME_REG->me_ink_color2.bits.ME_INK_CR0 = 0xcbfe;
                pHW_ME_REG->me_ink_color2.bits.ME_INK_CR1 = 0x0579;
                pHW_ME_REG->me_ink_color3.bits.ME_INK_CR2 = 0x8855;
                pHW_ME_REG->me_ink_color3.bits.ME_INK_CR3 = 0x8888;
                break;
            default:  // custom color
                // Set debug ink cb and cr mapping table.
                ::getPropInt("vendor.debug.hwme.ink_cb0", &temp, 0);
                pHW_ME_REG->me_ink_color0.bits.ME_INK_CB0 =
                    FW_ME_CLIP(temp, 0, 65535);
                ::getPropInt("vendor.debug.hwme.ink_cb1", &temp, 0);
                pHW_ME_REG->me_ink_color0.bits.ME_INK_CB1 =
                    FW_ME_CLIP(temp, 0, 65535);
                ::getPropInt("vendor.debug.hwme.ink_cb2", &temp, 0);
                pHW_ME_REG->me_ink_color1.bits.ME_INK_CB2 =
                    FW_ME_CLIP(temp, 0, 65535);
                ::getPropInt("vendor.debug.hwme.ink_cb3", &temp, 0);
                pHW_ME_REG->me_ink_color1.bits.ME_INK_CB3 =
                    FW_ME_CLIP(temp, 0, 65535);
                ::getPropInt("vendor.debug.hwme.ink_cr0", &temp, 0);
                pHW_ME_REG->me_ink_color2.bits.ME_INK_CR0 =
                    FW_ME_CLIP(temp, 0, 65535);
                ::getPropInt("vendor.debug.hwme.ink_cr1", &temp, 0);
                pHW_ME_REG->me_ink_color2.bits.ME_INK_CR1 =
                    FW_ME_CLIP(temp, 0, 65535);
                ::getPropInt("vendor.debug.hwme.ink_cr2", &temp, 0);
                pHW_ME_REG->me_ink_color3.bits.ME_INK_CR2 =
                    FW_ME_CLIP(temp, 0, 65535);
                ::getPropInt("vendor.debug.hwme.ink_cr3", &temp, 0);
                pHW_ME_REG->me_ink_color3.bits.ME_INK_CR3 =
                    FW_ME_CLIP(temp, 0, 65535);
                break;
        }
        // Set debug ink cb mask.
        ::getPropInt("vendor.debug.hwme.ink_cb_mask", &temp, 0);
        pHW_ME_REG->me_ink_mask.bits.ME_CB_MASK = FW_ME_CLIP(temp, 0, 65535);
        // Set debug ink cb mask.
        ::getPropInt("vendor.debug.hwme.ink_cr_mask", &temp, 0);
        pHW_ME_REG->me_ink_mask.bits.ME_CR_MASK = FW_ME_CLIP(temp, 0, 65535);
        // Set mv debug ink mvx value offset.
        ::getPropInt("vendor.debug.hwme.ink_mvx_ofst", &temp, 0);
        pHW_ME_REG->me_ink_mv_0.bits.ME_INK_MVX_OFST =
            FW_ME_CLIP(temp, -1024, 1023);
        // Set mv debug ink mvy value offset.
        ::getPropInt("vendor.debug.hwme.ink_mvy_ofst", &temp, 0);
        pHW_ME_REG->me_ink_mv_0.bits.ME_INK_MVY_OFST =
            FW_ME_CLIP(temp, -256, 255);
        // Set mv debug ink mvx thlz.
        ::getPropInt("vendor.debug.hwme.ink_mvx_thlz", &temp, 64);
        pHW_ME_REG->me_ink_mv_1.bits.ME_INK_MVX_THLZ =
            FW_ME_CLIP(temp, 1, 255);
        // Set mv debug ink mvx thle.
        ::getPropInt("vendor.debug.hwme.ink_mvx_thle", &temp, 128);
        pHW_ME_REG->me_ink_mv_1.bits.ME_INK_MVX_THLE =
            FW_ME_CLIP(temp, 1, 255);
        // Set mv debug ink mvy thlz.
        ::getPropInt("vendor.debug.hwme.ink_mvy_thlz", &temp, 16);
        pHW_ME_REG->me_ink_mv_1.bits.ME_INK_MVY_THLZ =
            FW_ME_CLIP(temp, 1, 63);
        // Set mv debug ink mvy thle.
        ::getPropInt("vendor.debug.hwme.ink_mvy_thle", &temp, 32);
        pHW_ME_REG->me_ink_mv_1.bits.ME_INK_MVY_THLE = FW_ME_CLIP(temp, 1, 63);
    }
}

void fw_me_update_me_mode0_part1(ISP_HW_ME_T* pHW_ME_REG) {
    pHW_ME_REG->me_top.bits.ME_FNL_MV_FLT_EN = 1;
    pHW_ME_REG->me_top.bits.ME_SLK_EN = 1;
    pHW_ME_REG->me_conf_ctrl.bits.ME_CONF_FORCE_VAL = 255;
    pHW_ME_REG->me_conf_ctrl.bits.ME_CONF_FORCE_EN = 0;
    pHW_ME_REG->me_conf_ctrl.bits.ME_CONF_LPF_BYPASS = 0;
    pHW_ME_REG->me_conf_ctrl.bits.ME_CONF_DLT_BYPASS = 0;
    pHW_ME_REG->me_conf_ctrl.bits.ME_CONF_RM_OTL_BYPASS = 0;
    pHW_ME_REG->me_conf_ctrl.bits.ME_CONF_MV_FLT_EN = 0;
    pHW_ME_REG->me_conf_ctrl.bits.ME_CONF_MV_EDGE_EN = 1;
    pHW_ME_REG->me_conf_ctrl.bits.ME_CONF_HARRIS_EN = 1;
    pHW_ME_REG->me_conf_ctrl.bits.ME_CONF_MV_EN = 1;
    pHW_ME_REG->me_conf_ctrl.bits.ME_CONF_SAD_EN = 1;
    pHW_ME_REG->me_conf_mv_blk_edge_1.bits.ME_CONF_MV_BLK_EDGE_WD = 64;
    pHW_ME_REG->me_conf_mv_blk_edge_1.bits.ME_CONF_MV_BLK_EDGE_TH = 0;
    pHW_ME_REG->me_conf_mv_blk_edge_2.bits.ME_CONF_MV_BLK_EDGE_EXT_THD0 = 0;
    pHW_ME_REG->me_conf_mv_blk_edge_2.bits.ME_CONF_MV_BLK_EDGE_EXT_THD1 = 2;
    pHW_ME_REG->me_conf_mv_blk_edge_2.bits.ME_CONF_MV_BLK_EDGE_EXT_THD2 = 50;
    pHW_ME_REG->me_conf_mv_blk_edge_3.bits.ME_CONF_MV_BLK_EDGE_COP_THD0 = 0;
    pHW_ME_REG->me_conf_mv_blk_edge_3.bits.ME_CONF_MV_BLK_EDGE_COP_THD1 = 0;
    pHW_ME_REG->me_conf_mv_blk_edge_3.bits.ME_CONF_MV_BLK_EDGE_COP_THD2 = 0;
    pHW_ME_REG->me_conf_param1.bits.ME_CONF_OLT_CNT_TH = 2;
    pHW_ME_REG->me_conf_param1.bits.ME_CONF_OLT_IDX_TH = 10;
    pHW_ME_REG->me_conf_param1.bits.ME_CONF_DIL_CNT_TH = 1;
    pHW_ME_REG->me_conf_param1.bits.ME_CONF_DIL_DST2ADJ_TH = 1;
    pHW_ME_REG->me_conf_param1.bits.ME_CONF_DIL_DST1ADJ_TH = 2;
    pHW_ME_REG->me_conf_param1.bits.ME_CONF_IDX2VAL_OFS = 255;
    pHW_ME_REG->me_conf_param2.bits.ME_CONF_IDX2VAL_SLP = 20;
    pHW_ME_REG->me_me_curr_blk_candidate_ctrl.bits.ME_ZERO_CANDIDATE_EN = 1;
    pHW_ME_REG->me_me_curr_blk_candidate_ctrl.bits.ME_AVGE_CANDIDATE_EN = 1;
    pHW_ME_REG->me_me_curr_blk_candidate_ctrl.bits.ME_HIER_CANDIDATE_EN = 1;
    pHW_ME_REG->me_me_curr_blk_candidate_ctrl.bits.ME_MV_PNLTY_EN = 1;
    pHW_ME_REG->me_me_curr_blk_candidate_ctrl.bits
        .ME_ADAPTIVE_ZERO_PNLTY_EN = 1;
    pHW_ME_REG->me_me_curr_blk_candidate_ctrl
        .bits.ME_ADAPTIVE_AVGE_PNLTY_EN = 1;
    pHW_ME_REG->me_me_curr_blk_candidate_ctrl.bits
        .ME_ADAPTIVE_TEMP_PNLTY_EN = 1;
    pHW_ME_REG->me_me_curr_blk_candidate_ctrl.bits
        .ME_ADAPTIVE_RAND_PNLTY_EN = 1;
    pHW_ME_REG->me_me_curr_blk_candidate_ctrl.bits
        .ME_ADAPTIVE_HIER_PNLTY_EN = 1;
    pHW_ME_REG->me_me_l0_curr_blk_cost_ctrl.bits.ME_L0_COST_VAR_THL_SHIFT = 5;
    pHW_ME_REG->me_me_l0_curr_blk_cost_ctrl.bits.ME_L0_COST_VAR_THL = 10;
    pHW_ME_REG->me_me_l0_curr_blk_cost_ctrl.bits.ME_L0_COST_VAR_STP = 10;
    pHW_ME_REG->me_me_l0_curr_blk_ctrl_1.bits.ME_L0_VAR_COR_TH = 1;
    pHW_ME_REG->me_me_l0_curr_blk_ctrl_1.bits.ME_L0_EDGE_PENLTY_TH = 8;
    pHW_ME_REG->me_me_l0_curr_blk_ctrl_1.bits.ME_L0_SAD_COR_TH = 4;
    pHW_ME_REG->me_me_l0_curr_blk_ctrl_1.bits.ME_L0_AC_SAD_COR_TH = 4;
    pHW_ME_REG->me_me_l0_curr_blk_ctrl_1.bits.ME_L0_CENSUS_TH = 0;
    pHW_ME_REG->me_me_l0_rand_pnlty_ctrl.bits.ME_L0_RAND_SAD_PENLTY = 4;
    pHW_ME_REG->me_me_l0_rand_pnlty_ctrl.bits.ME_L0_RND_GAIN = 4;
    pHW_ME_REG->me_me_l0_rand_pnlty_ctrl.bits.ME_L0_RND_PENLTY_HARRIS_WT = 4;
    pHW_ME_REG->me_me_l0_avg_pnlty_ctrl_1.bits.ME_L0_AVG_PENLTY_CTRL_DIST = 15;
    pHW_ME_REG->me_me_l0_avg_pnlty_ctrl_1.bits.ME_L0_AVG_PENLTY_CTRL_FLAT = 3;
    pHW_ME_REG->me_me_l0_avg_pnlty_ctrl_1.bits.ME_L0_AVG_1ST_PENLTY = 81;
    pHW_ME_REG->me_me_l0_avg_pnlty_ctrl_1.bits.ME_L0_AVG_2ND_PENLTY = 33;
    pHW_ME_REG->me_me_l0_tmpr_pnlty_ctrl_1.bits.ME_L0_TMPR_SAD_GAIN = 3;
    pHW_ME_REG->me_me_l0_tmpr_pnlty_ctrl_1.bits.ME_L0_TMPR_SAD_PENLTY = 10;
    pHW_ME_REG->me_me_l0_tmpr_pnlty_ctrl_1.bits.ME_L0_TMPR_2ND_PENLTY = 33;
    pHW_ME_REG->me_me_l0_hier_pnlty_ctrl.bits.ME_L0_HIER_SAD_PENLTY = 32;
    pHW_ME_REG->me_me_l0_hier_pnlty_ctrl.bits.ME_L0_HIER_GAIN = 3;
    pHW_ME_REG->me_me_l0_mv_pnlty_ctrl.bits.ME_L0_MVPNLTY_SEL = 4;
    pHW_ME_REG->me_me_l0_mv_pnlty_ctrl.bits.ME_L0_MVPNLTY_CLIP_EN = 0;
    pHW_ME_REG->me_me_l0_mv_pnlty_ctrl.bits.ME_L0_MVPNLTY_CLIP_TH = 38;
    pHW_ME_REG->me_me_l1_curr_blk_cost_ctrl.bits.ME_L1_COST_VAR_THL_SHIFT = 4;
    pHW_ME_REG->me_me_l1_curr_blk_cost_ctrl.bits.ME_L1_COST_VAR_THL = 10;
    pHW_ME_REG->me_me_l1_curr_blk_cost_ctrl.bits.ME_L1_COST_VAR_STP = 10;
    pHW_ME_REG->me_me_l1_curr_blk_ctrl_1.bits.ME_L1_VAR_COR_TH = 1;
    pHW_ME_REG->me_me_l1_curr_blk_ctrl_1.bits.ME_L1_EDGE_PENLTY_TH = 8;
    pHW_ME_REG->me_me_l1_curr_blk_ctrl_1.bits.ME_L1_SAD_COR_TH = 4;
    pHW_ME_REG->me_me_l1_curr_blk_ctrl_1.bits.ME_L1_AC_SAD_COR_TH = 4;
    pHW_ME_REG->me_me_l1_curr_blk_ctrl_1.bits.ME_L1_CENSUS_TH = 0;
    pHW_ME_REG->me_me_l1_rand_pnlty_ctrl.bits.ME_L1_RAND_SAD_PENLTY = 4;
    pHW_ME_REG->me_me_l1_rand_pnlty_ctrl.bits.ME_L1_RND_GAIN = 4;
    pHW_ME_REG->me_me_l1_rand_pnlty_ctrl.bits.ME_L1_RND_PENLTY_HARRIS_WT = 4;
    pHW_ME_REG->me_me_l1_avg_pnlty_ctrl_1.bits.ME_L1_AVG_PENLTY_CTRL_DIST = 15;
    pHW_ME_REG->me_me_l1_avg_pnlty_ctrl_1.bits.ME_L1_AVG_PENLTY_CTRL_FLAT = 3;
    pHW_ME_REG->me_me_l1_avg_pnlty_ctrl_1.bits.ME_L1_AVG_1ST_PENLTY = 81;
    pHW_ME_REG->me_me_l1_avg_pnlty_ctrl_1.bits.ME_L1_AVG_2ND_PENLTY = 33;
    pHW_ME_REG->me_me_l1_tmpr_pnlty_ctrl_1.bits.ME_L1_TMPR_SAD_GAIN = 3;
    pHW_ME_REG->me_me_l1_tmpr_pnlty_ctrl_1.bits.ME_L1_TMPR_SAD_PENLTY = 10;
    pHW_ME_REG->me_me_l1_tmpr_pnlty_ctrl_1.bits.ME_L1_TMPR_2ND_PENLTY = 33;
    pHW_ME_REG->me_me_l1_mv_pnlty_ctrl.bits.ME_L1_MVPNLTY_SEL = 4;
    pHW_ME_REG->me_me_l1_mv_pnlty_ctrl.bits.ME_L1_MVPNLTY_CLIP_EN = 0;
    pHW_ME_REG->me_me_l1_mv_pnlty_ctrl.bits.ME_L1_MVPNLTY_CLIP_TH = 38;
    pHW_ME_REG->me_me_l1_prepare_mv_ctrl.bits.ME_L1_MV_AVGCAND_DIFF_TH = 16;
    pHW_ME_REG->me_me_l1_prepare_mv_ctrl.bits.ME_L1_MV_RAND_X_GAIN = 1;
    pHW_ME_REG->me_me_l1_prepare_mv_ctrl.bits.ME_L1_MV_RAND_Y_GAIN = 1;
    pHW_ME_REG->me_me_search_range.bits.ME_L0_VER_SRCH_RNG = 16;
    pHW_ME_REG->me_me_search_range.bits.ME_L0_HOR_SRCH_RNG = 64;
    pHW_ME_REG->me_me_search_range.bits.ME_L1_VER_SRCH_RNG = 4;
    pHW_ME_REG->me_me_search_range.bits.ME_L1_HOR_SRCH_RNG = 16;
    pHW_ME_REG->me_mvp_search_range.bits.ME_MVP_MMG_VER_SRCH_RNG = 16;
    pHW_ME_REG->me_mvp_search_range.bits.ME_MVP_MMG_HOR_SRCH_RNG = 64;
    pHW_ME_REG->me_me_fmb_param1.bits.ME_FMB_HIER_EN = 1;
    pHW_ME_REG->me_me_mmg_mvcluster_param0.bits.ME_MV_CLUSTER_THD = 2;
    pHW_ME_REG->me_me_mmg_lcnf_param0.bits.ME_MMG_LCNF_FLAT_SCORE = 128;
    pHW_ME_REG->me_me_mmg_lcnf_param0.bits.ME_MMG_LCNF_OUTLIER_VAL = 0;
    pHW_ME_REG->me_me_mmg_lcnf_param1.bits.ME_MMG_LCNF_OUTLIER_SCOREX0 = 64;
    pHW_ME_REG->me_me_mmg_lcnf_param2.bits.ME_MMG_LCNF_OUTLIER_SCOREY0 = 0;
    pHW_ME_REG->me_me_mmg_lcnf_param3.bits.ME_MMG_LCNF_INLIER_SCOREX0 = 200;
    pHW_ME_REG->me_me_mmg_lcnf_param4.bits.ME_MMG_LCNF_INLIER_SCOREY0 = 0;
    pHW_ME_REG->me_me_mmg_lcnf_param5.bits.ME_MMG_LCNF_SLOPE_B = 0;
    pHW_ME_REG->me_me_mmg_lcnf_param5.bits.ME_MMG_LCNF_B_X0 = 0;
    pHW_ME_REG->me_me_mmg_lcnf_param6.bits.ME_MMG_LCNF_B_Y0 = 256;
    pHW_ME_REG->me_me_mmg_lcnf_param7.bits.ME_MMG_LCNF_C1_X0 = 0;
    pHW_ME_REG->me_me_mmg_lcnf_param7.bits.ME_MMG_LCNF_C2_X0 = 256;
    pHW_ME_REG->me_me_mmg_lcnf_param8.bits.ME_MMG_LCNF_SLOPE_C1 = 0;
    pHW_ME_REG->me_me_mmg_lcnf_param8.bits.ME_MMG_LCNF_C1_Y0 = 0;
    pHW_ME_REG->me_me_mmg_lcnf_param9.bits.ME_MMG_LCNF_SLOPE_C2 = 1;
    pHW_ME_REG->me_me_mmg_lcnf_param10.bits.ME_MMG_LCNF_C2_Y0 = 256;
    pHW_ME_REG->me_me_mmg_lcnf_param11.bits.ME_MMG_LCNF_SLOPE_CSCORE = 256;
    pHW_ME_REG->me_me_mmg_lcnf_param11.bits.ME_MMG_LCNF_SLOPE_D = 0;
    pHW_ME_REG->me_me_mmg_lcnf_param12.bits.ME_MMG_LCNF_D_Y0 = 256;
    pHW_ME_REG->me_me_mmg_lcnf_param13.bits.ME_MMG_LCNF_SLOPE_DSCORE = 73;
    pHW_ME_REG->me_conf_frm_stat1.bits.ME_FRM_LEV_HAR_THD = 4;
    pHW_ME_REG->me_conf_frm_stat1.bits.ME_FRM_LEV_FMB_THD = 7;
    pHW_ME_REG->me_conf_frm_stat2.bits.ME_FRM_LEV_MV_VAR_THD = 10;
    pHW_ME_REG->me_conf_mv.bits.ME_CONF_MV_TH = 2;
    pHW_ME_REG->me_conf_mv.bits.ME_CONF_MV_STEP = 5;
    pHW_ME_REG->me_conf_mv.bits.ME_CONF_HARRIS_OFS = 0;
    pHW_ME_REG->me_conf_mv.bits.ME_CONF_MVIDX_BLD_WEIGHT = 256;
    pHW_ME_REG->me_conf_harris_1.bits.ME_CONF_HARRIS_LUT_0 = 0;
    pHW_ME_REG->me_conf_harris_1.bits.ME_CONF_HARRIS_LUT_1 = 0;
    pHW_ME_REG->me_conf_harris_1.bits.ME_CONF_HARRIS_LUT_2 = 1;
    pHW_ME_REG->me_conf_harris_1.bits.ME_CONF_HARRIS_LUT_3 = 2;
    pHW_ME_REG->me_conf_harris_1.bits.ME_CONF_HARRIS_LUT_4 = 3;
    pHW_ME_REG->me_conf_harris_1.bits.ME_CONF_HARRIS_LUT_5 = 3;
    pHW_ME_REG->me_conf_harris_1.bits.ME_CONF_HARRIS_LUT_6 = 4;
    pHW_ME_REG->me_conf_harris_1.bits.ME_CONF_HARRIS_LUT_7 = 5;
    pHW_ME_REG->me_conf_harris_2.bits.ME_CONF_HARRIS_LUT_8 = 6;
    pHW_ME_REG->me_conf_harris_2.bits.ME_CONF_HARRIS_LUT_9 = 5;
    pHW_ME_REG->me_conf_harris_2.bits.ME_CONF_HARRIS_LUT_10 = 4;
    pHW_ME_REG->me_conf_harris_2.bits.ME_CONF_HARRIS_LUT_11 = 3;
    pHW_ME_REG->me_conf_harris_2.bits.ME_CONF_HARRIS_LUT_12 = 3;
    pHW_ME_REG->me_conf_harris_2.bits.ME_CONF_HARRIS_LUT_13 = 2;
    pHW_ME_REG->me_conf_harris_2.bits.ME_CONF_HARRIS_LUT_14 = 1;
    pHW_ME_REG->me_conf_harris_2.bits.ME_CONF_HARRIS_LUT_15 = 0;
    pHW_ME_REG->me_conf_harris_3.bits.ME_CONF_HARRIS_LUT_16 = 0;
    pHW_ME_REG->me_conf_sad.bits.ME_CONF_SAD_TH = 9;
    pHW_ME_REG->me_conf_sad.bits.ME_CONF_SAD_STEP = 32;
    pHW_ME_REG->me_conf_sad.bits.ME_CONF_SAD_MVVAR_THD = 0;
    pHW_ME_REG->me_conf_sad.bits.ME_CONF_SAD_DOG = 1;
    pHW_ME_REG->me_conf_slk_sad_1.bits.ME_SAD_STEP_THD0 = 16;
    pHW_ME_REG->me_conf_slk_sad_1.bits.ME_SAD_STEP_THD1 = 15;
    pHW_ME_REG->me_conf_slk_sad_1.bits.ME_SAD_STEP_THD2 = 14;
    pHW_ME_REG->me_conf_slk_sad_1.bits.ME_SAD_STEP_THD3 = 13;
    pHW_ME_REG->me_conf_slk_sad_2.bits.ME_SAD_STEP_THD4 = 12;
    pHW_ME_REG->me_conf_slk_sad_2.bits.ME_SAD_THD0 = 16;
    pHW_ME_REG->me_conf_slk_sad_2.bits.ME_SAD_THD1 = 16;
    pHW_ME_REG->me_conf_slk_sad_2.bits.ME_SAD_THD2 = 17;
    pHW_ME_REG->me_conf_slk_sad_3.bits.ME_SAD_THD3 = 18;
    pHW_ME_REG->me_conf_slk_sad_3.bits.ME_SAD_THD4 = 18;
    pHW_ME_REG->me_mv_fil.bits.ME_MV_BLD_HAR_TH0 = 10;
    pHW_ME_REG->me_mv_fil.bits.ME_MV_BLD_HAR_TH1 = 245;
    pHW_ME_REG->me_mv_fil.bits.ME_MV_MIN_MVFLT_WT = 0;
    pHW_ME_REG->me_mv_fil.bits.ME_MV_FLT_TB_SEL = 1;
    pHW_ME_REG->me_mv_bld_slf_wt_0.bits.ME_MV_BLD_SLF_WT_00 = 32;
    pHW_ME_REG->me_mv_bld_slf_wt_0.bits.ME_MV_BLD_SLF_WT_01 = 26;
    pHW_ME_REG->me_mv_bld_slf_wt_0.bits.ME_MV_BLD_SLF_WT_02 = 20;
    pHW_ME_REG->me_mv_bld_slf_wt_0.bits.ME_MV_BLD_SLF_WT_03 = 14;
    pHW_ME_REG->me_mv_bld_slf_wt_1.bits.ME_MV_BLD_SLF_WT_04 = 8;
    pHW_ME_REG->me_mv_bld_slf_wt_1.bits.ME_MV_BLD_SLF_WT_05 = 2;
    pHW_ME_REG->me_mv_bld_slf_wt_1.bits.ME_MV_BLD_SLF_WT_06 = 0;
    pHW_ME_REG->me_mv_bld_slf_wt_1.bits.ME_MV_BLD_SLF_WT_07 = 0;
    pHW_ME_REG->me_mv_bld_slf_wt_2.bits.ME_MV_BLD_SLF_WT_08 = 0;
    pHW_ME_REG->me_me_l0_curr_blk_ctrl_2.bits.ME_L0_PNLTY_GAIN = 10;
    pHW_ME_REG->me_me_l0_curr_blk_ctrl_2.bits.ME_L0_HARRIS_K = 164;
    pHW_ME_REG->me_me_l0_curr_blk_ctrl_2.bits.ME_L0_ZERO_SAD_PENLTY = 91;
    pHW_ME_REG->me_me_l0_denoise_ctrl1.bits.ME_L0_BLK_DENOISE_EN = 1;
    pHW_ME_REG->me_me_l0_denoise_ctrl1.bits
        .ME_L0_BLK_DENOISE_VAR_TCY_GAIN = 12;
}

void fw_me_update_me_mode0_part2(ISP_HW_ME_T* pHW_ME_REG) {
    pHW_ME_REG->me_me_l0_denoise_ctrl1.bits.ME_L0_BLK_DENOISE_VAR_SLK_LOG2 = 2;
    pHW_ME_REG->me_me_l0_denoise_ctrl1.bits.ME_L0_BLK_DENOISE_VAR_SLK_0 = 0;
    pHW_ME_REG->me_me_l0_denoise_ctrl1.bits.ME_L0_BLK_DENOISE_VAR_SLK_64 = 0;
    pHW_ME_REG->me_me_l0_denoise_ctrl2.bits.ME_L0_BLK_DENOISE_VAR_SLK_128 = 0;
    pHW_ME_REG->me_me_l0_denoise_ctrl2.bits.ME_L0_BLK_DENOISE_VAR_SLK_192 = 0;
    pHW_ME_REG->me_me_l0_denoise_ctrl2.bits.ME_L0_BLK_DENOISE_VAR_SLK_256 = 0;
    pHW_ME_REG->me_me_l0_denoise_ctrl2.bits.ME_L0_BLK_DENOISE_RESP_SLK_0 = 0;
    pHW_ME_REG->me_me_l0_denoise_ctrl3.bits.ME_L0_BLK_DENOISE_RESP_SLK_32 = 0;
    pHW_ME_REG->me_me_l0_denoise_ctrl3.bits.ME_L0_BLK_DENOISE_RESP_SLK_64 = 0;
    pHW_ME_REG->me_me_l0_denoise_ctrl3.bits.ME_L0_BLK_DENOISE_RESP_SLK_96 = 0;
    pHW_ME_REG->me_me_l0_denoise_ctrl3.bits.ME_L0_BLK_DENOISE_RESP_SLK_128 = 0;
    pHW_ME_REG->me_me_l0_denoise_ctrl4.bits.ME_L0_BLK_DENOISE_RESP_SLK_160 = 0;
    pHW_ME_REG->me_me_l0_denoise_ctrl4.bits.ME_L0_BLK_DENOISE_RESP_SLK_192 = 0;
    pHW_ME_REG->me_me_l0_denoise_ctrl4.bits.ME_L0_BLK_DENOISE_RESP_SLK_224 = 0;
    pHW_ME_REG->me_me_l0_denoise_ctrl4.bits.ME_L0_BLK_DENOISE_RESP_SLK_MAX = 0;
    pHW_ME_REG->me_me_l0_denoise_ctrl5.bits.ME_L0_BLK_STILL_RGN_DENOISE_EN = 1;
    pHW_ME_REG->me_me_l0_denoise_ctrl5.bits
    .ME_L0_BLK_DENOISE_EDGE_MATCH_GAIN = 8;
    pHW_ME_REG->me_me_l1_curr_blk_ctrl_2.bits.ME_L1_PNLTY_GAIN = 10;
    pHW_ME_REG->me_me_l1_curr_blk_ctrl_2.bits.ME_L1_HARRIS_K = 164;
    pHW_ME_REG->me_me_l1_curr_blk_ctrl_2.bits.ME_L1_ZERO_SAD_PENLTY = 91;
    pHW_ME_REG->me_me_l1_denoise_ctrl1.bits.ME_L1_BLK_DENOISE_EN = 1;
    pHW_ME_REG->me_me_l1_denoise_ctrl1.bits.
    ME_L1_BLK_DENOISE_VAR_TCY_GAIN = 12;
    pHW_ME_REG->me_me_l1_denoise_ctrl1.bits.ME_L1_BLK_DENOISE_VAR_SLK_LOG2 = 2;
    pHW_ME_REG->me_me_l1_denoise_ctrl1.bits.ME_L1_BLK_DENOISE_VAR_SLK_0 = 0;
    pHW_ME_REG->me_me_l1_denoise_ctrl1.bits.ME_L1_BLK_DENOISE_VAR_SLK_64 = 0;
    pHW_ME_REG->me_me_l1_denoise_ctrl2.bits.ME_L1_BLK_DENOISE_VAR_SLK_128 = 0;
    pHW_ME_REG->me_me_l1_denoise_ctrl2.bits.ME_L1_BLK_DENOISE_VAR_SLK_192 = 0;
    pHW_ME_REG->me_me_l1_denoise_ctrl2.bits.ME_L1_BLK_DENOISE_VAR_SLK_256 = 0;
    pHW_ME_REG->me_me_l1_denoise_ctrl2.bits.ME_L1_BLK_DENOISE_RESP_SLK_0 = 0;
    pHW_ME_REG->me_me_l1_denoise_ctrl3.bits.ME_L1_BLK_DENOISE_RESP_SLK_32 = 0;
    pHW_ME_REG->me_me_l1_denoise_ctrl3.bits.ME_L1_BLK_DENOISE_RESP_SLK_64 = 0;
    pHW_ME_REG->me_me_l1_denoise_ctrl3.bits.ME_L1_BLK_DENOISE_RESP_SLK_96 = 0;
    pHW_ME_REG->me_me_l1_denoise_ctrl3.bits.ME_L1_BLK_DENOISE_RESP_SLK_128 = 0;
    pHW_ME_REG->me_me_l1_denoise_ctrl4.bits.ME_L1_BLK_DENOISE_RESP_SLK_160 = 0;
    pHW_ME_REG->me_me_l1_denoise_ctrl4.bits.ME_L1_BLK_DENOISE_RESP_SLK_192 = 0;
    pHW_ME_REG->me_me_l1_denoise_ctrl4.bits.ME_L1_BLK_DENOISE_RESP_SLK_224 = 0;
    pHW_ME_REG->me_me_l1_denoise_ctrl4.bits.ME_L1_BLK_DENOISE_RESP_SLK_MAX = 0;
    pHW_ME_REG->me_me_l1_denoise_ctrl5.bits.ME_L1_BLK_STILL_RGN_DENOISE_EN = 1;
    pHW_ME_REG->me_me_l1_denoise_ctrl5.bits.
    ME_L1_BLK_DENOISE_EDGE_MATCH_GAIN = 8;
    pHW_ME_REG->me_me_mmg_mvcluster_param1.bits.ME_MV_CLUSTER_FMB_THD = 32;
    pHW_ME_REG->me_me_mmg_rst0.bits.ME_MMG_MV_PNLTY_GAIN = 10;
    pHW_ME_REG->me_me_mmg_rst1.bits.ME_MMG_CAND_PNLTY = 0;
    pHW_ME_REG->me_me_mmg_rst1.bits.ME_MMG_GLB_CONF_THD = 0;
    pHW_ME_REG->me_me_mmg_param0.bits.ME_MMG_PNLTY_CLIP_GAIN = 12;
    pHW_ME_REG->me_me_mmg_param1.bits.ME_MMG_SLK_SLOPE = 16;
    pHW_ME_REG->me_me_mmg_param1.bits.ME_MMG_SLK_X0 = 128;
    pHW_ME_REG->me_me_mmg_param2.bits.ME_MMG_MATCH_MV_THD = 4;
    pHW_ME_REG->me_me_mmg_param2.bits.ME_MMG_MATCH_SAD_THD = 550;
    pHW_ME_REG->me_me_l0_still_strip_ctrl_1.bits.ME_L0_STIL_SAD_THL = 200;
    pHW_ME_REG->me_me_l0_still_strip_ctrl_1.bits.ME_L0_STIL_SAD_STP = 15;
    pHW_ME_REG->me_me_l0_still_strip_ctrl_1.bits.ME_L0_STIL_AC_SAD_THL = 200;
    pHW_ME_REG->me_me_l0_still_strip_ctrl_1.bits.ME_L0_STIL_AC_SAD_STP = 15;
    pHW_ME_REG->me_me_l0_still_strip_ctrl_2.bits.ME_L0_STIL_HARRIS_TH = 512;
    pHW_ME_REG->me_me_l0_still_strip_ctrl_2.bits
    .ME_L0_STIL_EDGE_NOISE_TOL_RATIO = 16;
    pHW_ME_REG->me_me_l0_still_strip_ctrl_2.bits
    .ME_L0_STIL_EDGE_MAX_NOISE_TOL = 5;
    pHW_ME_REG->me_me_l0_still_strip_ctrl_3.bits
    .ME_L0_STIL_CUR_HOR_EDGE_RATIO = 16;
    pHW_ME_REG->me_me_l0_still_strip_ctrl_3.bits
    .ME_L0_STIL_CUR_VER_EDGE_RATIO = 16;
    pHW_ME_REG->me_me_l0_var_to_corner_level_ctrl1.bits
    .ME_L0_VAR2CORNER_GAIN_LOG2 = 4;
    pHW_ME_REG->me_me_l0_var_to_corner_level_ctrl1.bits
    .ME_L0_VAR2CORNER_LV7_TH = 156;
    pHW_ME_REG->me_me_l0_var_to_corner_level_ctrl1.bits
    .ME_L0_VAR2CORNER_LV6_TH = 125;
    pHW_ME_REG->me_me_l0_var_to_corner_level_ctrl1.bits
    .ME_L0_VAR2CORNER_LV5_TH = 81;
    pHW_ME_REG->me_me_l0_var_to_corner_level_ctrl2.bits
    .ME_L0_VAR2CORNER_LV4_TH = 38;
    pHW_ME_REG->me_me_l0_var_to_corner_level_ctrl2.bits
    .ME_L0_VAR2CORNER_LV3_TH = 31;
    pHW_ME_REG->me_me_l0_var_to_corner_level_ctrl2.bits
    .ME_L0_VAR2CORNER_LV2_TH = 25;
    pHW_ME_REG->me_me_l0_var_to_corner_level_ctrl2.bits
    .ME_L0_VAR2CORNER_LV1_TH = 15;
    pHW_ME_REG->me_me_l0_harris_to_corner_level_ctrl1.bits
    .ME_L0_HARRIS2CORNER_LV7_TH = -1000;
    pHW_ME_REG->me_me_l0_harris_to_corner_level_ctrl1.bits
    .ME_L0_HARRIS2CORNER_LV6_TH = -100;
    pHW_ME_REG->me_me_l0_harris_to_corner_level_ctrl2.bits
    .ME_L0_HARRIS2CORNER_LV5_TH = -10;
    pHW_ME_REG->me_me_l0_harris_to_corner_level_ctrl2.bits
    .ME_L0_HARRIS2CORNER_LV4_TH = -10;
    pHW_ME_REG->me_me_l0_harris_to_corner_level_ctrl3.bits
    .ME_L0_HARRIS2CORNER_LV3_TH = -10;
    pHW_ME_REG->me_me_l0_harris_to_corner_level_ctrl3.bits
    .ME_L0_HARRIS2CORNER_LV2_TH = -10;
    pHW_ME_REG->me_me_l0_harris_to_corner_level_ctrl4.bits
    .ME_L0_HARRIS2CORNER_LV1_TH = -3;
    pHW_ME_REG->me_me_l0_harris_to_corner_level_ctrl5.bits
    .ME_L0_HARRIS2CORNER_EDGE_LV2_TH = 100;
    pHW_ME_REG->me_me_l0_harris_to_corner_level_ctrl5.bits
    .ME_L0_HARRIS2CORNER_EDGE_LV2_LV = 3;
    pHW_ME_REG->me_me_l0_harris_to_corner_level_ctrl6.bits
    .ME_L0_HARRIS2CORNER_EDGE_LV1_TH = 0;
    pHW_ME_REG->me_me_l0_harris_to_corner_level_ctrl6.bits
    .ME_L0_HARRIS2CORNER_EDGE_LV1_LV = 3;
    pHW_ME_REG->me_me_l1_still_strip_ctrl_1.bits.ME_L1_STIL_SAD_THL = 200;
    pHW_ME_REG->me_me_l1_still_strip_ctrl_1.bits.ME_L1_STIL_SAD_STP = 15;
    pHW_ME_REG->me_me_l1_still_strip_ctrl_1.bits.ME_L1_STIL_AC_SAD_THL = 200;
    pHW_ME_REG->me_me_l1_still_strip_ctrl_1.bits.ME_L1_STIL_AC_SAD_STP = 15;
    pHW_ME_REG->me_me_l1_still_strip_ctrl_2.bits.ME_L1_STIL_HARRIS_TH = 512;
    pHW_ME_REG->me_me_l1_still_strip_ctrl_2.bits
    .ME_L1_STIL_EDGE_NOISE_TOL_RATIO = 16;
    pHW_ME_REG->me_me_l1_still_strip_ctrl_2.bits
    .ME_L1_STIL_EDGE_MAX_NOISE_TOL = 5;
    pHW_ME_REG->me_me_l1_still_strip_ctrl_3.bits
    .ME_L1_STIL_CUR_HOR_EDGE_RATIO = 16;
    pHW_ME_REG->me_me_l1_still_strip_ctrl_3.bits
    .ME_L1_STIL_CUR_VER_EDGE_RATIO = 16;
    pHW_ME_REG->me_me_l1_var_to_corner_level_ctrl1
    .bits.ME_L1_VAR2CORNER_GAIN_LOG2 = 4;
    pHW_ME_REG->me_me_l1_var_to_corner_level_ctrl1
    .bits.ME_L1_VAR2CORNER_LV7_TH = 156;
    pHW_ME_REG->me_me_l1_var_to_corner_level_ctrl1.bits
    .ME_L1_VAR2CORNER_LV6_TH = 125;
    pHW_ME_REG->me_me_l1_var_to_corner_level_ctrl1.bits
    .ME_L1_VAR2CORNER_LV5_TH = 81;
    pHW_ME_REG->me_me_l1_var_to_corner_level_ctrl2.bits
    .ME_L1_VAR2CORNER_LV4_TH = 38;
    pHW_ME_REG->me_me_l1_var_to_corner_level_ctrl2.bits
    .ME_L1_VAR2CORNER_LV3_TH = 31;
    pHW_ME_REG->me_me_l1_var_to_corner_level_ctrl2.bits
    .ME_L1_VAR2CORNER_LV2_TH = 25;
    pHW_ME_REG->me_me_l1_var_to_corner_level_ctrl2.bits
    .ME_L1_VAR2CORNER_LV1_TH = 15;
    pHW_ME_REG->me_me_l1_harris_to_corner_level_ctrl1.bits
    .ME_L1_HARRIS2CORNER_LV7_TH = -1000;
    pHW_ME_REG->me_me_l1_harris_to_corner_level_ctrl1.bits
    .ME_L1_HARRIS2CORNER_LV6_TH = -100;
    pHW_ME_REG->me_me_l1_harris_to_corner_level_ctrl2.bits
    .ME_L1_HARRIS2CORNER_LV5_TH = -10;
    pHW_ME_REG->me_me_l1_harris_to_corner_level_ctrl2.bits
    .ME_L1_HARRIS2CORNER_LV4_TH = -10;
    pHW_ME_REG->me_me_l1_harris_to_corner_level_ctrl3.bits
    .ME_L1_HARRIS2CORNER_LV3_TH = -10;
    pHW_ME_REG->me_me_l1_harris_to_corner_level_ctrl3.bits
    .ME_L1_HARRIS2CORNER_LV2_TH = -10;
    pHW_ME_REG->me_me_l1_harris_to_corner_level_ctrl4.bits
    .ME_L1_HARRIS2CORNER_LV1_TH = -3;
    pHW_ME_REG->me_me_l1_harris_to_corner_level_ctrl5.bits
    .ME_L1_HARRIS2CORNER_EDGE_LV2_TH = 100;
    pHW_ME_REG->me_me_l1_harris_to_corner_level_ctrl5.bits
    .ME_L1_HARRIS2CORNER_EDGE_LV2_LV = 3;
    pHW_ME_REG->me_me_l1_harris_to_corner_level_ctrl6.bits
    .ME_L1_HARRIS2CORNER_EDGE_LV1_TH = 0;
    pHW_ME_REG->me_me_l1_harris_to_corner_level_ctrl6.bits
    .ME_L1_HARRIS2CORNER_EDGE_LV1_LV = 3;
    pHW_ME_REG->me_me_fmb_param0.bits.ME_FMB_RESP_THL_1 = 32;
    pHW_ME_REG->me_me_fmb_param0.bits.ME_FMB_RESP_THL_2 = 512;
    pHW_ME_REG->me_me_fmb_param0.bits.ME_FMB_DS16_WEIGHT = 8;
    pHW_ME_REG->me_me_fmb_param0.bits.ME_FMB_BLK_LVL_THL = 48;
    pHW_ME_REG->me_me_fmb_param1.bits.ME_FMB_CENSUS_OFST = 12;
    pHW_ME_REG->me_me_fmb_param1.bits.ME_FMB_CENSUS_THL = 8;
    pHW_ME_REG->me_me_fmb_param1.bits.ME_FMB_RESP_GAIN = 16;
    pHW_ME_REG->me_me_fmb_param1.bits.ME_FMB_RESP_SHIFT = 1;
    pHW_ME_REG->me_conf_mv.bits.ME_CONF_MV_MAX = 10;
    pHW_ME_REG->me_conf_sad.bits.ME_CONF_SAD_MAX = 10;
    pHW_ME_REG->me_conf_mv_blk_edge_1.bits.ME_CONF_MV_BLK_EDGE_MAX = 15;
    pHW_ME_REG->me_conf_mv_fil.bits.ME_CONF_MV_FIL_MAX = 10;
    pHW_ME_REG->me_me_gmm_param0.bits.ME_GMM_TRANSLATION_BLEND_EN = 1;
    pHW_ME_REG->me_me_gmm_param0.bits.ME_GMM_EN = 1;
    pHW_ME_REG->me_me_gmm_param1.bits.ME_GMM_TRANSLATION_MVX = 0;
    pHW_ME_REG->me_me_gmm_param1.bits.ME_GMM_TRANSLATION_MVY = 0;
    pHW_ME_REG->me_me_gmm_param2.bits.ME_GMM_TRANSLATION_BLEND_WEIGHT = 0;
    pHW_ME_REG->me_me_gmm_param2.bits.ME_GMM_BLENDING_WEIGHT = 0;
    pHW_ME_REG->me_conf_mv_fil.bits.ME_CONF_MV_FIL_TH = 2;
    pHW_ME_REG->me_conf_mv_fil.bits.ME_CONF_MV_FIL_STEP = 8;
    pHW_ME_REG->me_me_luma_cmps_ctrl.bits.ME_LUMA_CMPS_FUNC = 2;
    pHW_ME_REG->me_me_luma_cmps_ctrl.bits.ME_LUMA_CMPS_COR_QUARTER = 4;
    pHW_ME_REG->me_me_luma_cmps_ctrl.bits.ME_LUMA_CMPS_WT_BIN_TH1 = 8;
    pHW_ME_REG->me_me_luma_cmps_ctrl.bits.ME_LUMA_CMPS_WT_BIN_TH2 = 4;
    pHW_ME_REG->me_me_curr_blk_ctrl_1.bits.ME_MV_SORT_EN = 1;
    pHW_ME_REG->me_me_curr_blk_ctrl_1.bits.ME_MV_CAND_NUM_UP = 10;
    pHW_ME_REG->me_me_curr_blk_ctrl_1.bits.ME_MV_MED_NZBLK_SEL = 3;
    pHW_ME_REG->me_me_curr_blk_ctrl_1.bits.ME_SAD2MVP_ANTINOISE_EN = 0;
    pHW_ME_REG->me_me_curr_blk_ctrl_2.bits.ME_HARRIS_CORN_FORCE = 0;
    pHW_ME_REG->me_me_curr_blk_ctrl_2.bits.ME_FORCE_HARRIS_RESP_VALUE = 0;
    pHW_ME_REG->me_me_curr_blk_ctrl_3.bits.ME_VARIANCE_FORCE = 0;
    pHW_ME_REG->me_me_curr_blk_ctrl_3.bits.ME_FORCE_VARIANCE_VALUE = 0;
    pHW_ME_REG->me_me_curr_blk_ctrl_4.bits.ME_CORNER_LEVEL_FORCE = 0;
    pHW_ME_REG->me_me_curr_blk_ctrl_4.bits.ME_FORCE_CORNER_LEVEL_VALUE = 0;
    pHW_ME_REG->me_me_curr_blk_ctrl_4.bits.ME_STILL_REGION_FORCE = 0;
    pHW_ME_REG->me_me_curr_blk_ctrl_4.bits.ME_FORCE_STILRGN_FCTR_VALUE = 0;
    pHW_ME_REG->me_me_curr_blk_cost_ctrl_1.bits.ME_COST_APL_THL_APPLY = 8;
    pHW_ME_REG->me_me_curr_blk_cost_ctrl_1.bits.ME_COST_APL_STP_APPLY = 8;
    pHW_ME_REG->me_me_curr_blk_cost_ctrl_1.bits.ME_COST_APL_THL_NAPPLY = 4;
    pHW_ME_REG->me_me_curr_blk_cost_ctrl_1.bits.ME_COST_APL_STP_NAPPLY = 4;
    pHW_ME_REG->me_me_curr_blk_cost_ctrl_2.bits.ME_COST_APL_APPLY_WT = 1;
    pHW_ME_REG->me_me_curr_blk_cost_ctrl_2.bits.ME_SAD_BLENDING_FORCE_MODE = 0;
    pHW_ME_REG->me_me_curr_blk_cost_ctrl_2.bits.ME_SAD_BLENDING_FORCE_WT = 4;
    pHW_ME_REG->me_me_l0_rand_horz_lut_1.bits.ME_L0_RNDTBL_H1 = 2;
    pHW_ME_REG->me_me_l0_rand_horz_lut_1.bits.ME_L0_RNDTBL_H2 = 8;
    pHW_ME_REG->me_me_l0_rand_horz_lut_1.bits.ME_L0_RNDTBL_H3 = 12;
    pHW_ME_REG->me_me_l0_rand_horz_lut_1.bits.ME_L0_RNDTBL_H4 = 16;
    pHW_ME_REG->me_me_l0_rand_horz_lut_2.bits.ME_L0_RNDTBL_H5 = 24;
    pHW_ME_REG->me_me_l0_rand_vert_lut_1.bits.ME_L0_RNDTBL_V1 = 2;
    pHW_ME_REG->me_me_l0_rand_vert_lut_1.bits.ME_L0_RNDTBL_V2 = 8;
    pHW_ME_REG->me_me_l0_rand_vert_lut_1.bits.ME_L0_RNDTBL_V3 = 12;
    pHW_ME_REG->me_me_l0_rand_vert_lut_1.bits.ME_L0_RNDTBL_V4 = 16;
    pHW_ME_REG->me_me_l0_rand_vert_lut_2.bits.ME_L0_RNDTBL_V5 = 24;
    pHW_ME_REG->me_me_l0_prepare_mv_ctrl.bits.ME_L0_MV_AVGCAND_DIFF_TH = 16;
    pHW_ME_REG->me_me_l0_prepare_mv_ctrl.bits.ME_L0_MV_RAND_X_GAIN = 1;
    pHW_ME_REG->me_me_l0_prepare_mv_ctrl.bits.ME_L0_MV_RAND_Y_GAIN = 1;
    pHW_ME_REG->me_me_l1_rand_horz_lut_1.bits.ME_L1_RNDTBL_H1 = 2;
    pHW_ME_REG->me_me_l1_rand_horz_lut_1.bits.ME_L1_RNDTBL_H2 = 8;
    pHW_ME_REG->me_me_l1_rand_horz_lut_1.bits.ME_L1_RNDTBL_H3 = 12;
    pHW_ME_REG->me_me_l1_rand_horz_lut_1.bits.ME_L1_RNDTBL_H4 = 16;
    pHW_ME_REG->me_me_l1_rand_horz_lut_2.bits.ME_L1_RNDTBL_H5 = 24;
    pHW_ME_REG->me_me_l1_rand_vert_lut_1.bits.ME_L1_RNDTBL_V1 = 2;
    pHW_ME_REG->me_me_l1_rand_vert_lut_1.bits.ME_L1_RNDTBL_V2 = 8;
    pHW_ME_REG->me_me_l1_rand_vert_lut_1.bits.ME_L1_RNDTBL_V3 = 12;
    pHW_ME_REG->me_me_l1_rand_vert_lut_1.bits.ME_L1_RNDTBL_V4 = 16;
    pHW_ME_REG->me_me_l1_rand_vert_lut_2.bits.ME_L1_RNDTBL_V5 = 24;
    pHW_ME_REG->me_me_l0_histogram_mv_1.bits
    .ME_L0_PROP_TEXTURE_BLK_CENSUS_TH0 = 0;
    pHW_ME_REG->me_me_l0_histogram_mv_1.bits
    .ME_L0_PROP_TEXTURE_BLK_CENSUS_TH1 = 1;
    pHW_ME_REG->me_me_l0_histogram_mv_1.bits
    .ME_L0_PROP_TEXTURE_BLK_CENSUS_TH2 = 3;
    pHW_ME_REG->me_me_l0_histogram_mv_1.bits
    .ME_L0_PROP_TEXTURE_BLK_CENSUS_TH3 = 5;
    pHW_ME_REG->me_me_l0_histogram_mv_2.bits
    .ME_L0_PROP_TEXTURE_BLK_VAR_LEVEL = 5;
    pHW_ME_REG->me_me_l0_histogram_mv_2.bits.ME_L0_PROP_FLAT_BLK_VAR_LEVEL = 2;
    pHW_ME_REG->me_me_l0_histogram_mv_2.bits
    .ME_L0_PROP_HISTOGRAM_MV_MARGIN_X = 1;
    pHW_ME_REG->me_me_l0_histogram_mv_2.bits
    .ME_L0_PROP_HISTOGRAM_MV_MARGIN_Y = 1;
    pHW_ME_REG->me_me_l0_histogram_mv_2.bits.ME_L0_PROP_CONSTANT_PNLTY = 1;
    pHW_ME_REG->me_me_l0_histogram_mv_2.bits
    .ME_L0_PROP_MV_PNLTY_LEVEL_SCALE = 1;
    pHW_ME_REG->me_me_l0_histogram_mv_3.bits.ME_L0_PROP_MV_PNLTY_SCALE0 = 1;
    pHW_ME_REG->me_me_l0_histogram_mv_3.bits.ME_L0_PROP_MV_PNLTY_SCALE1 = 2;
    pHW_ME_REG->me_me_l0_histogram_mv_3.bits.ME_L0_PROP_MV_PNLTY_SCALE2 = 4;
    pHW_ME_REG->me_me_l0_histogram_mv_3.bits.ME_L0_PROP_MV_PNLTY_SCALE3 = 8;
    pHW_ME_REG->me_me_l0_histogram_mv_4.bits.ME_L0_PROP_MV_PNLTY_SCALE4 = 16;
    pHW_ME_REG->me_me_l0_histogram_mv_4.bits.ME_L0_PROP_MV_PNLTY_SCALE5 = 32;
    pHW_ME_REG->me_me_l0_histogram_mv_4.bits.ME_L0_PROP_MV_PNLTY_SCALE6 = 64;
    pHW_ME_REG->me_me_l0_histogram_mv_4.bits.ME_L0_PROP_MV_PNLTY_SCALE7 = 128;
    pHW_ME_REG->me_me_l1_histogram_mv_1.bits
    .ME_L1_PROP_TEXTURE_BLK_CENSUS_TH0 = 0;
    pHW_ME_REG->me_me_l1_histogram_mv_1.bits
    .ME_L1_PROP_TEXTURE_BLK_CENSUS_TH1 = 1;
    pHW_ME_REG->me_me_l1_histogram_mv_1.bits
    .ME_L1_PROP_TEXTURE_BLK_CENSUS_TH2 = 3;
    pHW_ME_REG->me_me_l1_histogram_mv_1.bits
    .ME_L1_PROP_TEXTURE_BLK_CENSUS_TH3 = 5;
    pHW_ME_REG->me_me_l1_histogram_mv_2.bits
    .ME_L1_PROP_TEXTURE_BLK_VAR_LEVEL = 5;
    pHW_ME_REG->me_me_l1_histogram_mv_2.bits.ME_L1_PROP_FLAT_BLK_VAR_LEVEL = 2;
    pHW_ME_REG->me_me_l1_histogram_mv_2.bits
    .ME_L1_PROP_HISTOGRAM_MV_MARGIN_X = 1;
    pHW_ME_REG->me_me_l1_histogram_mv_2.bits
    .ME_L1_PROP_HISTOGRAM_MV_MARGIN_Y = 1;
    pHW_ME_REG->me_me_l1_histogram_mv_2.bits.ME_L1_PROP_CONSTANT_PNLTY = 1;
    pHW_ME_REG->me_me_l1_histogram_mv_2.bits
    .ME_L1_PROP_MV_PNLTY_LEVEL_SCALE = 4;
    pHW_ME_REG->me_me_l1_histogram_mv_3.bits.ME_L1_PROP_MV_PNLTY_SCALE0 = 1;
    pHW_ME_REG->me_me_l1_histogram_mv_3.bits.ME_L1_PROP_MV_PNLTY_SCALE1 = 2;
    pHW_ME_REG->me_me_l1_histogram_mv_3.bits.ME_L1_PROP_MV_PNLTY_SCALE2 = 4;
    pHW_ME_REG->me_me_l1_histogram_mv_3.bits.ME_L1_PROP_MV_PNLTY_SCALE3 = 8;
    pHW_ME_REG->me_me_l1_histogram_mv_4.bits.ME_L1_PROP_MV_PNLTY_SCALE4 = 16;
    pHW_ME_REG->me_me_l1_histogram_mv_4.bits.ME_L1_PROP_MV_PNLTY_SCALE5 = 32;
    pHW_ME_REG->me_me_l1_histogram_mv_4.bits.ME_L1_PROP_MV_PNLTY_SCALE6 = 64;
    pHW_ME_REG->me_me_l1_histogram_mv_4.bits.ME_L1_PROP_MV_PNLTY_SCALE7 = 128;
    pHW_ME_REG->me_me_histogram_mv_1.bits.ME_PROP_MAX_S0_TEMP_WEIGHT = 1;
    pHW_ME_REG->me_me_histogram_mv_1.bits.ME_PROP_MAX_TEMP_WEIGHT = 1;
    pHW_ME_REG->me_me_histogram_mv_1.bits.ME_PROP_MAX_SPAT_WEIGHT = 8;
    pHW_ME_REG->me_me_histogram_mv_1.bits.ME_HIER_WEIGHT = 1;
    pHW_ME_REG->me_me_histogram_mv_1.bits.ME_ASSIST_WEIGHT = 1;
    pHW_ME_REG->me_me_histogram_mv_1.bits.ME_TEMP_WEIGHT = 1;
    pHW_ME_REG->me_me_histogram_mv_1.bits.ME_S0_TEMP_WEIGHT = 0;
    pHW_ME_REG->me_me_histogram_mv_1.bits.ME_NON_PROP_SPAT_WEIGHT = 2;
    pHW_ME_REG->me_me_histogram_mv_2.bits.ME_FLAT_BLK_SPAT_WEIGHT1 = 2;
    pHW_ME_REG->me_me_histogram_mv_2.bits.ME_FLAT_BLK_SPAT_WEIGHT2 = 3;
    pHW_ME_REG->me_me_histogram_mv_2.bits.ME_FLAT_BLK_SPAT_WEIGHT3 = 4;
    pHW_ME_REG->me_me_histogram_mv_2.bits.ME_FLAT_BLK_SPAT_WEIGHT4 = 5;
    pHW_ME_REG->me_me_histogram_mv_2.bits.ME_TEXTURE_BLK_SPAT_WEIGHT1 = 2;
    pHW_ME_REG->me_me_histogram_mv_2.bits.ME_TEXTURE_BLK_SPAT_WEIGHT2 = 2;
    pHW_ME_REG->me_me_histogram_mv_2.bits.ME_TEXTURE_BLK_SPAT_WEIGHT3 = 2;
    pHW_ME_REG->me_me_histogram_mv_2.bits.ME_TEXTURE_BLK_SPAT_WEIGHT4 = 2;
    pHW_ME_REG->me_me_histogram_mv_3.bits.ME_PROP_MV_PNLTY_WEIGHT_TH0 = 8;
    pHW_ME_REG->me_me_histogram_mv_3.bits.ME_PROP_MV_PNLTY_WEIGHT_TH1 = 7;
    pHW_ME_REG->me_me_histogram_mv_3.bits.ME_PROP_MV_PNLTY_WEIGHT_TH2 = 6;
    pHW_ME_REG->me_me_histogram_mv_3.bits.ME_PROP_MV_PNLTY_WEIGHT_TH3 = 5;
    pHW_ME_REG->me_me_histogram_mv_3.bits.ME_PROP_MV_PNLTY_WEIGHT_TH4 = 4;
    pHW_ME_REG->me_me_histogram_mv_3.bits.ME_PROP_MV_PNLTY_WEIGHT_TH5 = 3;
    pHW_ME_REG->me_me_histogram_mv_3.bits.ME_PROP_MV_PNLTY_WEIGHT_TH6 = 2;
    pHW_ME_REG->me_me_histogram_mv_3.bits.ME_PROP_MV_PNLTY_WEIGHT_TH7 = 1;
    pHW_ME_REG->me_me_histogram_mv_4.bits.ME_PROP_WEIGHT_NORMALIZE = 3;
    pHW_ME_REG->me_me_histogram_mv_4.bits.ME_PROP_HIER_CAND_USED = 1;
    pHW_ME_REG->me_me_histogram_mv_4.bits.ME_TEMP_WEIGHT_ADJUST_HIER = 1;
    pHW_ME_REG->me_me_histogram_mv_4.bits.ME_SPAT_WEIGHT_ADJUST_HIER = 0;
    pHW_ME_REG->me_me_histogram_mv_4.bits.ME_ADDITIONAL_WEIGHT_HIER = 1;
    pHW_ME_REG->me_me_histogram_mv_4.bits.ME_PROP_HIER_CAND_MARGIN_X = 2;
    pHW_ME_REG->me_me_histogram_mv_4.bits.ME_PROP_HIER_CAND_MARGIN_Y = 2;
    pHW_ME_REG->me_me_histogram_mv_4.bits.ME_PROP_NUM_HISTO_MV_USED = 7;
    pHW_ME_REG->me_me_histogram_mv_5.bits.ME_PROP_ASSIST_CAND_USED = 0;
    pHW_ME_REG->me_me_histogram_mv_5.bits.ME_TEMP_WEIGHT_ADJUST_MMG = 0;
    pHW_ME_REG->me_me_histogram_mv_5.bits.ME_SPAT_WEIGHT_ADJUST_MMG = 0;
    pHW_ME_REG->me_me_histogram_mv_5.bits.ME_ADDITIONAL_WEIGHT_MMG = 2;
    pHW_ME_REG->me_me_histogram_mv_5.bits.ME_ADDITIONAL_WEIGHT_SCALE1_MMG = 4;
    pHW_ME_REG->me_me_histogram_mv_5.bits.ME_ADDITIONAL_WEIGHT_SCALE2_MMG = 2;
    pHW_ME_REG->me_me_histogram_mv_5.bits.ME_ADDITIONAL_WEIGHT_SCALE3_MMG = 1;
    pHW_ME_REG->me_me_histogram_mv_5.bits.ME_HISTOGRAM_MV_EN = 0;
    pHW_ME_REG->me_me_histogram_mv_6.bits.ME_PROP_MMG_DISTANCE_MARGIN = 8;
    pHW_ME_REG->me_me_histogram_mv_6.bits.ME_PROP_DISTANCE_SCALE1_MMG = 16;
    pHW_ME_REG->me_me_histogram_mv_6.bits.ME_PROP_DISTANCE_SCALE2_MMG = 32;
    pHW_ME_REG->me_me_histogram_mv_6.bits.ME_PROP_DISTANCE_SCALE3_MMG = 48;
    pHW_ME_REG->me_me_frm_stat_ctrl.bits.ME_L0_SAD_SUM_DENOISE_EN = 1;
    pHW_ME_REG->me_me_frm_stat_ctrl.bits.ME_L0_AC_SAD_SUM_DENOISE_EN = 1;
    pHW_ME_REG->me_me_frm_stat_ctrl.bits.ME_L1_SAD_SUM_DENOISE_EN = 1;
    pHW_ME_REG->me_me_frm_stat_ctrl.bits.ME_L1_AC_SAD_SUM_DENOISE_EN = 1;
    pHW_ME_REG->me_me_tcy_slope_ctrl1.bits.ME_TCY_SLOPE_0 = 32;
    pHW_ME_REG->me_me_tcy_slope_ctrl1.bits.ME_TCY_SLOPE_1 = 32;
    pHW_ME_REG->me_me_tcy_slope_ctrl1.bits.ME_TCY_SLOPE_2 = 32;
    pHW_ME_REG->me_me_tcy_slope_ctrl1.bits.ME_TCY_SLOPE_3 = 32;
    pHW_ME_REG->me_me_tcy_slope_ctrl2.bits.ME_TCY_SLOPE_4 = 32;
    pHW_ME_REG->me_me_tcy_slope_ctrl2.bits.ME_TCY_SLOPE_5 = 32;
    pHW_ME_REG->me_me_tcy_slope_ctrl2.bits.ME_TCY_SLOPE_6 = 32;
    pHW_ME_REG->me_me_tcy_slope_ctrl2.bits.ME_TCY_SLOPE_7 = 32;
    pHW_ME_REG->me_me_tcy_slope_ctrl3.bits.ME_TCY_SLOPE_8 = 32;
    pHW_ME_REG->me_me_tcy_slope_ctrl3.bits.ME_TCY_SLOPE_9 = 32;
    pHW_ME_REG->me_me_tcy_slope_ctrl3.bits.ME_TCY_SLOPE_A = 32;
    pHW_ME_REG->me_me_tcy_slope_ctrl3.bits.ME_TCY_SLOPE_B = 32;
    pHW_ME_REG->me_me_tcy_slope_ctrl4.bits.ME_TCY_SLOPE_C = 32;
    pHW_ME_REG->me_me_tcy_slope_ctrl4.bits.ME_TCY_SLOPE_D = 32;
    pHW_ME_REG->me_me_tcy_slope_ctrl4.bits.ME_TCY_SLOPE_E = 32;
    pHW_ME_REG->me_me_tcy_slope_ctrl4.bits.ME_TCY_SLOPE_F = 32;
    pHW_ME_REG->me_me_l0_denoise_ctrl5.bits.ME_L0_BLK_DENOISE_SAD_TCY_GAIN = 0;
    pHW_ME_REG->me_me_l0_denoise_ctrl5.bits.ME_L0_BLK_DENOISE_SAD_SLK_LOG2 = 0;
    pHW_ME_REG->me_me_l0_denoise_ctrl6.bits.ME_L0_BLK_DENOISE_SAD_SLK_0 = 0;
    pHW_ME_REG->me_me_l0_denoise_ctrl6.bits.ME_L0_BLK_DENOISE_SAD_SLK_64 = 0;
    pHW_ME_REG->me_me_l0_denoise_ctrl6.bits.ME_L0_BLK_DENOISE_SAD_SLK_128 = 0;
    pHW_ME_REG->me_me_l0_denoise_ctrl6.bits.ME_L0_BLK_DENOISE_SAD_SLK_192 = 0;
    pHW_ME_REG->me_me_l0_denoise_ctrl7.bits.ME_L0_BLK_DENOISE_SAD_SLK_256 = 0;
    pHW_ME_REG->me_me_l0_denoise_ctrl7.bits
    .ME_L0_BLK_DENOISE_AC_SAD_TCY_GAIN = 0;
    pHW_ME_REG->me_me_l0_denoise_ctrl7.bits
    .ME_L0_BLK_DENOISE_AC_SAD_SLK_LOG2 = 0;
    pHW_ME_REG->me_me_l0_denoise_ctrl7.bits.ME_L0_BLK_DENOISE_AC_SAD_SLK_0 = 0;
    pHW_ME_REG->me_me_l0_denoise_ctrl8.bits
    .ME_L0_BLK_DENOISE_AC_SAD_SLK_64 = 0;
    pHW_ME_REG->me_me_l0_denoise_ctrl8.bits
    .ME_L0_BLK_DENOISE_AC_SAD_SLK_128 = 0;
    pHW_ME_REG->me_me_l0_denoise_ctrl8.bits
    .ME_L0_BLK_DENOISE_AC_SAD_SLK_192 = 0;
    pHW_ME_REG->me_me_l0_denoise_ctrl8.bits
    .ME_L0_BLK_DENOISE_AC_SAD_SLK_256 = 0;
    pHW_ME_REG->me_me_l1_denoise_ctrl5.bits.ME_L1_BLK_DENOISE_SAD_TCY_GAIN = 0;
    pHW_ME_REG->me_me_l1_denoise_ctrl5.bits.ME_L1_BLK_DENOISE_SAD_SLK_LOG2 = 0;
    pHW_ME_REG->me_me_l1_denoise_ctrl6.bits.ME_L1_BLK_DENOISE_SAD_SLK_0 = 0;
    pHW_ME_REG->me_me_l1_denoise_ctrl6.bits.ME_L1_BLK_DENOISE_SAD_SLK_64 = 0;
    pHW_ME_REG->me_me_l1_denoise_ctrl6.bits.ME_L1_BLK_DENOISE_SAD_SLK_128 = 0;
    pHW_ME_REG->me_me_l1_denoise_ctrl6.bits.ME_L1_BLK_DENOISE_SAD_SLK_192 = 0;
    pHW_ME_REG->me_me_l1_denoise_ctrl7.bits.ME_L1_BLK_DENOISE_SAD_SLK_256 = 0;
    pHW_ME_REG->me_me_l1_denoise_ctrl7.bits
    .ME_L1_BLK_DENOISE_AC_SAD_TCY_GAIN = 0;
    pHW_ME_REG->me_me_l1_denoise_ctrl7.bits
    .ME_L1_BLK_DENOISE_AC_SAD_SLK_LOG2 = 0;
    pHW_ME_REG->me_me_l1_denoise_ctrl7.bits.ME_L1_BLK_DENOISE_AC_SAD_SLK_0 = 0;
    pHW_ME_REG->me_me_l1_denoise_ctrl8.bits
    .ME_L1_BLK_DENOISE_AC_SAD_SLK_64 = 0;
    pHW_ME_REG->me_me_l1_denoise_ctrl8.bits
    .ME_L1_BLK_DENOISE_AC_SAD_SLK_128 = 0;
    pHW_ME_REG->me_me_l1_denoise_ctrl8.bits
    .ME_L1_BLK_DENOISE_AC_SAD_SLK_192 = 0;
    pHW_ME_REG->me_me_l1_denoise_ctrl8.bits
    .ME_L1_BLK_DENOISE_AC_SAD_SLK_256 = 0;
    pHW_ME_REG->me_hw2_apl_ctrl.bits.ME_APPLY_APL_OFFSET_RW = 0;
    pHW_ME_REG->me_me_mmg_param3.bits.ME_MMG_CLUSTER_MV0_X = 0;
    pHW_ME_REG->me_me_mmg_param3.bits.ME_MMG_CLUSTER_MV0_Y = 0;
    pHW_ME_REG->me_me_mmg_model0.bits.ME_MMG_MM_COEF0 = 0;
    pHW_ME_REG->me_me_mmg_model1.bits.ME_MMG_MM_COEF1 = 0;
    pHW_ME_REG->me_me_mmg_model2.bits.ME_MMG_MM_COEF2 = 0;
    pHW_ME_REG->me_me_mmg_model3.bits.ME_MMG_MM_COEF3 = 0;
    pHW_ME_REG->me_me_mmg_model4.bits.ME_MMG_MM_COEF4 = 0;
    pHW_ME_REG->me_me_mmg_model5.bits.ME_MMG_MM_COEF5 = 0;
    pHW_ME_REG->me_me_mmg_model6.bits.ME_MMG_MM_COEF6 = 0;
    pHW_ME_REG->me_me_mmg_model7.bits.ME_MMG_MM_COEF7 = 0;
    pHW_ME_REG->me_me_mmg_rgn00.bits.ME_MMG_RGN_INLIER_RTO_00 = 0;
    pHW_ME_REG->me_me_mmg_rgn00.bits.ME_MMG_RGN_INLIER_RTO_01 = 0;
    pHW_ME_REG->me_me_mmg_rgn04.bits.ME_MMG_RGN_INLIER_RTO_02 = 0;
    pHW_ME_REG->me_me_mmg_rgn04.bits.ME_MMG_RGN_INLIER_RTO_03 = 0;
    pHW_ME_REG->me_me_mmg_rgn08.bits.ME_MMG_RGN_INLIER_RTO_04 = 0;
    pHW_ME_REG->me_me_mmg_rgn08.bits.ME_MMG_RGN_INLIER_RTO_05 = 0;
    pHW_ME_REG->me_me_mmg_rgn0c.bits.ME_MMG_RGN_INLIER_RTO_06 = 0;
    pHW_ME_REG->me_me_mmg_rgn0c.bits.ME_MMG_RGN_INLIER_RTO_07 = 0;
    pHW_ME_REG->me_me_mmg_rgn10.bits.ME_MMG_RGN_INLIER_RTO_10 = 0;
    pHW_ME_REG->me_me_mmg_rgn10.bits.ME_MMG_RGN_INLIER_RTO_11 = 0;
    pHW_ME_REG->me_me_mmg_rgn14.bits.ME_MMG_RGN_INLIER_RTO_12 = 0;
    pHW_ME_REG->me_me_mmg_rgn14.bits.ME_MMG_RGN_INLIER_RTO_13 = 0;
    pHW_ME_REG->me_me_mmg_rgn18.bits.ME_MMG_RGN_INLIER_RTO_14 = 0;
    pHW_ME_REG->me_me_mmg_rgn18.bits.ME_MMG_RGN_INLIER_RTO_15 = 0;
    pHW_ME_REG->me_me_mmg_rgn1c.bits.ME_MMG_RGN_INLIER_RTO_16 = 0;
    pHW_ME_REG->me_me_mmg_rgn1c.bits.ME_MMG_RGN_INLIER_RTO_17 = 0;
    pHW_ME_REG->me_me_mmg_rgn20.bits.ME_MMG_RGN_INLIER_RTO_20 = 0;
    pHW_ME_REG->me_me_mmg_rgn20.bits.ME_MMG_RGN_INLIER_RTO_21 = 0;
    pHW_ME_REG->me_me_mmg_rgn24.bits.ME_MMG_RGN_INLIER_RTO_22 = 0;
    pHW_ME_REG->me_me_mmg_rgn24.bits.ME_MMG_RGN_INLIER_RTO_23 = 0;
    pHW_ME_REG->me_me_mmg_rgn28.bits.ME_MMG_RGN_INLIER_RTO_24 = 0;
    pHW_ME_REG->me_me_mmg_rgn28.bits.ME_MMG_RGN_INLIER_RTO_25 = 0;
    pHW_ME_REG->me_me_mmg_rgn2c.bits.ME_MMG_RGN_INLIER_RTO_26 = 0;
    pHW_ME_REG->me_me_mmg_rgn2c.bits.ME_MMG_RGN_INLIER_RTO_27 = 0;
    pHW_ME_REG->me_me_mmg_rgn30.bits.ME_MMG_RGN_INLIER_RTO_30 = 0;
    pHW_ME_REG->me_me_mmg_rgn30.bits.ME_MMG_RGN_INLIER_RTO_31 = 0;
    pHW_ME_REG->me_me_mmg_rgn34.bits.ME_MMG_RGN_INLIER_RTO_32 = 0;
    pHW_ME_REG->me_me_mmg_rgn34.bits.ME_MMG_RGN_INLIER_RTO_33 = 0;
    pHW_ME_REG->me_me_mmg_rgn38.bits.ME_MMG_RGN_INLIER_RTO_34 = 0;
    pHW_ME_REG->me_me_mmg_rgn38.bits.ME_MMG_RGN_INLIER_RTO_35 = 0;
    pHW_ME_REG->me_me_mmg_rgn3c.bits.ME_MMG_RGN_INLIER_RTO_36 = 0;
    pHW_ME_REG->me_me_mmg_rgn3c.bits.ME_MMG_RGN_INLIER_RTO_37 = 0;
    pHW_ME_REG->me_me_mmg_rgn40.bits.ME_MMG_RGN_INLIER_RTO_40 = 0;
    pHW_ME_REG->me_me_mmg_rgn40.bits.ME_MMG_RGN_INLIER_RTO_41 = 0;
    pHW_ME_REG->me_me_mmg_rgn44.bits.ME_MMG_RGN_INLIER_RTO_42 = 0;
    pHW_ME_REG->me_me_mmg_rgn44.bits.ME_MMG_RGN_INLIER_RTO_43 = 0;
    pHW_ME_REG->me_me_mmg_rgn48.bits.ME_MMG_RGN_INLIER_RTO_44 = 0;
    pHW_ME_REG->me_me_mmg_rgn48.bits.ME_MMG_RGN_INLIER_RTO_45 = 0;
    pHW_ME_REG->me_me_mmg_rgn4c.bits.ME_MMG_RGN_INLIER_RTO_46 = 0;
    pHW_ME_REG->me_me_mmg_rgn4c.bits.ME_MMG_RGN_INLIER_RTO_47 = 0;
    pHW_ME_REG->me_me_mmg_rgn50.bits.ME_MMG_RGN_INLIER_RTO_50 = 0;
    pHW_ME_REG->me_me_mmg_rgn50.bits.ME_MMG_RGN_INLIER_RTO_51 = 0;
    pHW_ME_REG->me_me_mmg_rgn54.bits.ME_MMG_RGN_INLIER_RTO_52 = 0;
    pHW_ME_REG->me_me_mmg_rgn54.bits.ME_MMG_RGN_INLIER_RTO_53 = 0;
    pHW_ME_REG->me_me_mmg_rgn58.bits.ME_MMG_RGN_INLIER_RTO_54 = 0;
    pHW_ME_REG->me_me_mmg_rgn58.bits.ME_MMG_RGN_INLIER_RTO_55 = 0;
    pHW_ME_REG->me_me_mmg_rgn5c.bits.ME_MMG_RGN_INLIER_RTO_56 = 0;
    pHW_ME_REG->me_me_mmg_rgn5c.bits.ME_MMG_RGN_INLIER_RTO_57 = 0;
    pHW_ME_REG->me_me_mmg_rst0.bits.ME_MMG_MM_GLB_CONF = 0;
}

void fw_me_update_mock_mode(ISP_HW_ME_T* pHW_ME_REG) {
    memset(pHW_ME_REG, 0, sizeof(ISP_HW_ME_T));
    fw_me_update_me_mode0_part1(pHW_ME_REG);
    fw_me_update_me_mode0_part2(pHW_ME_REG);
}
