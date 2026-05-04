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

#ifndef AAA_AAAHAL_INCLUDE_PRIVATE_MT6985_CAMSYS_MTK_CAM_REG_USER_H_
#define AAA_AAAHAL_INCLUDE_PRIVATE_MT6985_CAMSYS_MTK_CAM_REG_USER_H_

#include <all/cam_raw_register.h>

/* All contents in this file are confidential and can't be not open source */

/**
 *    D I R E C T  W R I T T E N  R E G I S T E R
 */

/**
 * Mediatek camera bpc tuning setting
 * All the member of this structure are confidential
 */
struct mtk_cam_uapi_regmap_raw_bpc {
        REG_R_BPC_BPC_FUNC_CON          BPC_BPC_FUNC_CON;
        REG_R_BPC_BPC_IN_TH_1           BPC_BPC_IN_TH_1;
        REG_R_BPC_BPC_IN_TH_2           BPC_BPC_IN_TH_2;
        REG_R_BPC_BPC_IN_TH_3           BPC_BPC_IN_TH_3;
        REG_R_BPC_BPC_IN_TH_4           BPC_BPC_IN_TH_4;
        REG_R_BPC_BPC_IN_TH_5           BPC_BPC_IN_TH_5;
        REG_R_BPC_BPC_C_TH_1            BPC_BPC_C_TH_1;
        REG_R_BPC_BPC_C_TH_2            BPC_BPC_C_TH_2;
        REG_R_BPC_BPC_C_TH_3            BPC_BPC_C_TH_3;
        REG_R_BPC_BPC_DET               BPC_BPC_DET;
        REG_R_BPC_BPC_COR               BPC_BPC_COR;
        REG_R_BPC_BPC_RANK              BPC_BPC_RANK;
        REG_R_BPC_BPC_BLD_1             BPC_BPC_BLD_1;
        REG_R_BPC_BPC_BLD_2             BPC_BPC_BLD_2;
        REG_R_BPC_BPC_LL                BPC_BPC_LL;
        REG_R_BPC_CT_CON                BPC_CT_CON;
        REG_R_BPC_CT_BLD_1              BPC_CT_BLD_1;
        REG_R_BPC_CT_BLD_2              BPC_CT_BLD_2;
        REG_R_BPC_PDC_CON               BPC_PDC_CON;
        REG_R_BPC_PDC_CUR_BI            BPC_PDC_CUR_BI;
        REG_R_BPC_PDC_TH_N              BPC_PDC_TH_N;
        REG_R_BPC_PDC_DIFF_TH_GR_1      BPC_PDC_DIFF_TH_GR_1;
        REG_R_BPC_PDC_DIFF_TH_GR_2      BPC_PDC_DIFF_TH_GR_2;
        REG_R_BPC_PDC_DIFF_TH_GR_3      BPC_PDC_DIFF_TH_GR_3;
        REG_R_BPC_PDC_DIFF_TH_GR_SLP    BPC_PDC_DIFF_TH_GR_SLP;
        REG_R_BPC_PDC_DIFF_TH_GB_1      BPC_PDC_DIFF_TH_GB_1;
        REG_R_BPC_PDC_DIFF_TH_GB_2      BPC_PDC_DIFF_TH_GB_2;
        REG_R_BPC_PDC_DIFF_TH_GB_3      BPC_PDC_DIFF_TH_GB_3;
        REG_R_BPC_PDC_DIFF_TH_GB_SLP    BPC_PDC_DIFF_TH_GB_SLP;
        REG_R_BPC_PDC_DIFF_TH_R_1       BPC_PDC_DIFF_TH_R_1;
        REG_R_BPC_PDC_DIFF_TH_R_2       BPC_PDC_DIFF_TH_R_2;
        REG_R_BPC_PDC_DIFF_TH_R_3       BPC_PDC_DIFF_TH_R_3;
        REG_R_BPC_PDC_DIFF_TH_R_SLP     BPC_PDC_DIFF_TH_R_SLP;
        REG_R_BPC_PDC_DIFF_TH_B_1       BPC_PDC_DIFF_TH_B_1;
        REG_R_BPC_PDC_DIFF_TH_B_2       BPC_PDC_DIFF_TH_B_2;
        REG_R_BPC_PDC_DIFF_TH_B_3       BPC_PDC_DIFF_TH_B_3;
        REG_R_BPC_PDC_DIFF_TH_B_SLP     BPC_PDC_DIFF_TH_B_SLP;
        REG_R_BPC_PDC_BLD_WT            BPC_PDC_BLD_WT;
        REG_R_BPC_PDC_OS_TH             BPC_PDC_OS_TH;
        REG_R_BPC_BPC_OBC_ZOFST         BPC_BPC_OBC_ZOFST;
        REG_R_BPC_BPC_KBP_EXC_CON       BPC_BPC_KBP_EXC_CON;
        REG_R_BPC_BPC_AUX_MAP_FW        BPC_BPC_AUX_MAP_FW;
        REG_R_BPC_CT_RCCC_CT_FW         BPC_CT_RCCC_CT_FW;
};

/**
 * Mediatek camera cac tuning setting
 * All the member of this structure are confidential
 */
struct mtk_cam_uapi_regmap_raw_cac {
        REG_R_CAC_SIZE          CAC_SIZE;
        REG_R_CAC_FULL_SIZE     CAC_FULL_SIZE;
        REG_R_CAC_TBL_SIZE      CAC_TBL_SIZE;
        REG_R_CAC_FULL_TBL_SIZE CAC_FULL_TBL_SIZE;
        REG_R_CAC_OFFSET        CAC_OFFSET;
        REG_R_CAC_ATPG          CAC_ATPG;
        REG_R_CAC_TILE          CAC_TILE;
        REG_R_CAC_HW_CONFIG     CAC_HW_CONFIG;
};

/**
 * Mediatek camera ccm tuning setting
 * All the member of this structure are confidential
 */
struct mtk_cam_uapi_regmap_raw_ccm {
        REG_R_CCM_CNV_1         CCM_CNV_1;
        REG_R_CCM_CNV_2         CCM_CNV_2;
        REG_R_CCM_CNV_3         CCM_CNV_3;
        REG_R_CCM_CNV_4         CCM_CNV_4;
        REG_R_CCM_CNV_5         CCM_CNV_5;
        REG_R_CCM_CNV_6         CCM_CNV_6;
};

/**
 * Mediatek camera cgn tuning setting
 * All the member of this structure are confidential
 */
struct mtk_cam_uapi_regmap_raw_cgn {
        REG_R_CGN_GAIN  CGN_GAIN;
};

/**
 * Mediatek camera dm tuning setting
 * All the member of this structure are confidential
 */
struct mtk_cam_uapi_regmap_raw_dm {
        REG_R_DM_INTP_CRS       DM_INTP_CRS;
        REG_R_DM_INTP_NAT       DM_INTP_NAT;
        REG_R_DM_INTP_AUG       DM_INTP_AUG;
        REG_R_DM_LUMA_LUT1      DM_LUMA_LUT1;
        REG_R_DM_LUMA_LUT2      DM_LUMA_LUT2;
        REG_R_DM_SL_CTL         DM_SL_CTL;
        REG_R_DM_HFTD_CTL       DM_HFTD_CTL;
        REG_R_DM_NR_STR         DM_NR_STR;
        REG_R_DM_NR_ACT         DM_NR_ACT;
        REG_R_DM_HF_STR         DM_HF_STR;
        REG_R_DM_HF_ACT1        DM_HF_ACT1;
        REG_R_DM_HF_ACT2        DM_HF_ACT2;
        REG_R_DM_CLIP           DM_CLIP;
        REG_R_DM_DSB            DM_DSB;
        REG_R_DM_P1_ACT         DM_P1_ACT;
        REG_R_DM_LR_RAT         DM_LR_RAT;
        REG_R_DM_HFTD_CTL2      DM_HFTD_CTL2;
        REG_R_DM_EST_CTL        DM_EST_CTL;
        REG_R_DM_SPARE_2        DM_SPARE_2;
        REG_R_DM_SPARE_3        DM_SPARE_3;
        REG_R_DM_INT_CTL        DM_INT_CTL;
        REG_R_DM_EE             DM_EE;
        REG_R_DM_LMT            DM_LMT;
        REG_R_DM_RCCC           DM_RCCC;
        REG_R_DM_HFD_1          DM_HFD_1;
        REG_R_DM_HFD_2          DM_HFD_2;
};

/**
 * Mediatek camera fus tuning setting
 * All the member of this structure are confidential
 */
struct mtk_cam_uapi_regmap_raw_fus {
        REG_R_FUS_RATIO_01      FUS_RATIO_01;
        REG_R_FUS_RATIO_02      FUS_RATIO_02;
        REG_R_FUS_RATIO_12      FUS_RATIO_12;
        REG_R_FUS_TUNE_OS0      FUS_TUNE_OS0;
        REG_R_FUS_TUNE_OS1      FUS_TUNE_OS1;
        REG_R_FUS_TUNE_OS2      FUS_TUNE_OS2;
        REG_R_FUS_TUNE_MO       FUS_TUNE_MO;
        REG_R_FUS_MO_TH_0       FUS_MO_TH_0;
        REG_R_FUS_MO_TH_1       FUS_MO_TH_1;
        REG_R_FUS_MO_TH_2       FUS_MO_TH_2;
        REG_R_FUS_MO_TH_3       FUS_MO_TH_3;
        REG_R_FUS_MO_TH_4       FUS_MO_TH_4;
        REG_R_FUS_MO_TH_5       FUS_MO_TH_5;
        REG_R_FUS_MO_TH_6       FUS_MO_TH_6;
        REG_R_FUS_MO_TH_7       FUS_MO_TH_7;
        REG_R_FUS_MO_TH_8       FUS_MO_TH_8;
        REG_R_FUS_MO_TH_9       FUS_MO_TH_9;
        REG_R_FUS_PFUS0         FUS_PFUS0;
        REG_R_FUS_PFUS1         FUS_PFUS1;
        REG_R_FUS_PFUS2         FUS_PFUS2;
        REG_R_FUS_NR_TUNE_0     FUS_NR_TUNE_0;
        REG_R_FUS_NR_NM_0       FUS_NR_NM_0;
        REG_R_FUS_NR_TUNE_1     FUS_NR_TUNE_1;
        REG_R_FUS_NR_NM_1       FUS_NR_NM_1;
        REG_R_FUS_NR_TUNE_2     FUS_NR_TUNE_2;
        REG_R_FUS_NR_NM_2       FUS_NR_NM_2;
        REG_R_FUS_NR_ANC_0      FUS_NR_ANC_0;
        REG_R_FUS_NR_ANC_1      FUS_NR_ANC_1;
        REG_R_FUS_NR_ANC_2      FUS_NR_ANC_2;
        REG_R_FUS_NR_NMH_0      FUS_NR_NMH_0;
        REG_R_FUS_NR_NMH_1      FUS_NR_NMH_1;
        REG_R_FUS_NR_NMH_2      FUS_NR_NMH_2;
        REG_R_FUS_CONFIG        FUS_CONFIG;
};

/**
 * Mediatek camera g2c tuning setting
 * All the member of this structure are confidential
 */
struct mtk_cam_uapi_regmap_raw_g2c {
        REG_R_G2C_CONV_0A       G2C_CONV_0A;
        REG_R_G2C_CONV_0B       G2C_CONV_0B;
        REG_R_G2C_CONV_1A       G2C_CONV_1A;
        REG_R_G2C_CONV_1B       G2C_CONV_1B;
        REG_R_G2C_CONV_2A       G2C_CONV_2A;
        REG_R_G2C_CONV_2B       G2C_CONV_2B;
};

#define MTK_CAM_UAPI_GGM_LUT (256)
/**
 * Mediatek camera ggm tuning setting
 * All the member of this structure are confidential
 */
struct mtk_cam_uapi_regmap_raw_ggm {
        REG_R_GGM_LUT   GGM_LUT[MTK_CAM_UAPI_GGM_LUT];
        REG_R_GGM_CTRL  GGM_CTRL;
};

/**
 * Mediatek camera hlr tuning setting
 * All the member of this structure are confidential
 */
struct mtk_cam_uapi_regmap_raw_hlr {
        REG_R_HLR_EST_Y0        HLR_EST_Y0;
        REG_R_HLR_EST_Y1        HLR_EST_Y1;
        REG_R_HLR_EST_Y2        HLR_EST_Y2;
        REG_R_HLR_EST_Y3        HLR_EST_Y3;
        REG_R_HLR_EST_X0        HLR_EST_X0;
        REG_R_HLR_EST_X1        HLR_EST_X1;
        REG_R_HLR_EST_X2        HLR_EST_X2;
        REG_R_HLR_EST_X3        HLR_EST_X3;
        REG_R_HLR_EST_S0        HLR_EST_S0;
        REG_R_HLR_EST_S1        HLR_EST_S1;
        REG_R_HLR_EST_S2        HLR_EST_S2;
        REG_R_HLR_LMG           HLR_LMG;
        REG_R_HLR_PRT           HLR_PRT;
        REG_R_HLR_CLP           HLR_CLP;
        REG_R_HLR_EFCT          HLR_EFCT;
        REG_R_HLR_EST_DYN       HLR_EST_DYN;
        REG_R_HLR_LINK          HLR_LINK;
};

/**
 * Mediatek camera lsc tuning setting
 * All the member of this structure are confidential
 */
struct mtk_cam_uapi_regmap_raw_lsc {
        REG_R_LSC_RATIO LSC_RATIO;
};

/**
 * Mediatek camera ltms tuning setting
 * All the member of this structure are confidential
 */
struct mtk_cam_uapi_regmap_raw_ltms {
        REG_R_LTMS_MAX_DIV      LTMS_MAX_DIV;
        REG_R_LTMS_BLKHIST_LB   LTMS_BLKHIST_LB;
        REG_R_LTMS_BLKHIST_MB   LTMS_BLKHIST_MB;
        REG_R_LTMS_BLKHIST_UB   LTMS_BLKHIST_UB;
        REG_R_LTMS_BLKHIST_INT  LTMS_BLKHIST_INT;
        REG_R_LTMS_CLIP_TH_CAL  LTMS_CLIP_TH_CAL;
        REG_R_LTMS_CLIP_TH_LB   LTMS_CLIP_TH_LB;
        REG_R_LTMS_CLIP_TH_HB   LTMS_CLIP_TH_HB;
        REG_R_LTMS_GLBHIST_INT  LTMS_GLBHIST_INT;
};

#define MTK_CAM_UAPI_LTM_CURVE_SIZE_2 (1728)
#define MTK_CAM_UAPI_LTM_CLP_SIZE_2 (108)
/**
 * Mediatek camera ltm tuning setting
 * All the member of this structure are confidential
 */
struct mtk_cam_uapi_regmap_raw_ltm {
        REG_R_LTM_CTRL          LTM_CTRL;
        REG_R_LTM_BLK_NUM       LTM_BLK_NUM;
        REG_R_LTM_MAX_DIV       LTM_MAX_DIV;
        REG_R_LTM_CLIP          LTM_CLIP;
        REG_R_LTM_CFG           LTM_CFG;
        REG_R_LTM_CLIP_TH       LTM_CLIP_TH;
        REG_R_LTM_GAIN_MAP      LTM_GAIN_MAP;
        REG_R_LTM_CVNODE_GRP0   LTM_CVNODE_GRP0;
        REG_R_LTM_CVNODE_GRP1   LTM_CVNODE_GRP1;
        REG_R_LTM_CVNODE_GRP2   LTM_CVNODE_GRP2;
        REG_R_LTM_CVNODE_GRP3   LTM_CVNODE_GRP3;
        REG_R_LTM_CVNODE_GRP4   LTM_CVNODE_GRP4;
        REG_R_LTM_CVNODE_GRP5   LTM_CVNODE_GRP5;
        REG_R_LTM_CVNODE_GRP6   LTM_CVNODE_GRP6;
        REG_R_LTM_CVNODE_GRP7   LTM_CVNODE_GRP7;
        REG_R_LTM_CVNODE_GRP8   LTM_CVNODE_GRP8;
        REG_R_LTM_CVNODE_GRP9   LTM_CVNODE_GRP9;
        REG_R_LTM_CVNODE_GRP10  LTM_CVNODE_GRP10;
        REG_R_LTM_CVNODE_GRP11  LTM_CVNODE_GRP11;
        REG_R_LTM_CVNODE_GRP12  LTM_CVNODE_GRP12;
        REG_R_LTM_CVNODE_GRP13  LTM_CVNODE_GRP13;
        REG_R_LTM_CVNODE_GRP14  LTM_CVNODE_GRP14;
        REG_R_LTM_CVNODE_GRP15  LTM_CVNODE_GRP15;
        REG_R_LTM_CVNODE_GRP16  LTM_CVNODE_GRP16;
        REG_R_LTM_OUT_STR       LTM_OUT_STR;
        REG_R_LTM_ACT_WIN_X     LTM_ACT_WIN_X;
        REG_R_LTM_ACT_WIN_Y     LTM_ACT_WIN_Y;
        REG_R_LTMTC_CURVE       LTMTC_CURVE[MTK_CAM_UAPI_LTM_CURVE_SIZE_2];
        REG_R_LTMTC_CLP         LTMTC_CLP[MTK_CAM_UAPI_LTM_CLP_SIZE_2];
};

/**
 * Mediatek camera obc tuning setting
 * All the member of this structure are confidential
 */
struct mtk_cam_uapi_regmap_raw_obc {
        REG_R_OBC_DBS           OBC_DBS;
        REG_R_OBC_OFFSET_R      OBC_OFFSET_R;
        REG_R_OBC_OFFSET_GR     OBC_OFFSET_GR;
        REG_R_OBC_OFFSET_GB     OBC_OFFSET_GB;
        REG_R_OBC_OFFSET_B      OBC_OFFSET_B;
        REG_R_OBC_FRAC_OFST_RB  OBC_FRAC_OFST_RB;
        REG_R_OBC_FRAC_OFST_G   OBC_FRAC_OFST_G;
        REG_R_OBC_GRAY_BLD_0    OBC_GRAY_BLD_0;
        REG_R_OBC_GRAY_BLD_1    OBC_GRAY_BLD_1;
        REG_R_OBC_WBG_RB        OBC_WBG_RB;
        REG_R_OBC_WBG_G         OBC_WBG_G;
        REG_R_OBC_WBIG_RB       OBC_WBIG_RB;
        REG_R_OBC_WBIG_G        OBC_WBIG_G;
        REG_R_OBC_OBG_RB        OBC_OBG_RB;
        REG_R_OBC_OBG_G         OBC_OBG_G;
        REG_R_OBC_ACT_WIN_X     OBC_ACT_WIN_X;
        REG_R_OBC_ACT_WIN_Y     OBC_ACT_WIN_Y;
};

/**
 * Mediatek camera qbpc tuning setting
 * All the member of this structure are confidential
 */
struct mtk_cam_uapi_regmap_raw_qbpc {
        REG_R_QBPC_TBL_CTL              QBPC_TBL_CTL;
        REG_R_QBPC_DPD_CTL_1            QBPC_DPD_CTL_1;
        REG_R_QBPC_DPD_CTL_2            QBPC_DPD_CTL_2;
        REG_R_QBPC_RC_CTL_1             QBPC_RC_CTL_1;
        REG_R_QBPC_RC_CTL_2             QBPC_RC_CTL_2;
        REG_R_QBPC_BPD_CTL              QBPC_BPD_CTL;
        REG_R_QBPC_BPD_R1_CTL_1         QBPC_BPD_R1_CTL_1;
        REG_R_QBPC_BPD_R1_CTL_2         QBPC_BPD_R1_CTL_2;
        REG_R_QBPC_BPD_R1_CTL_3         QBPC_BPD_R1_CTL_3;
        REG_R_QBPC_BPD_R1_CTL_4         QBPC_BPD_R1_CTL_4;
        REG_R_QBPC_BPD_R1_CTL_5         QBPC_BPD_R1_CTL_5;
        REG_R_QBPC_BPD_R2_CTL_1         QBPC_BPD_R2_CTL_1;
        REG_R_QBPC_BPD_R2_CTL_2         QBPC_BPD_R2_CTL_2;
        REG_R_QBPC_BPD_R2_CTL_3         QBPC_BPD_R2_CTL_3;
        REG_R_QBPC_BPD_R2_CTL_4         QBPC_BPD_R2_CTL_4;
        REG_R_QBPC_BPD_R2_CTL_5         QBPC_BPD_R2_CTL_5;
        REG_R_QBPC_BPD_R3_CTL_1         QBPC_BPD_R3_CTL_1;
        REG_R_QBPC_BPD_R3_CTL_2         QBPC_BPD_R3_CTL_2;
        REG_R_QBPC_BPD_R3_CTL_3         QBPC_BPD_R3_CTL_3;
        REG_R_QBPC_BPD_R3_CTL_4         QBPC_BPD_R3_CTL_4;
        REG_R_QBPC_BPD_R3_CTL_5         QBPC_BPD_R3_CTL_5;
        REG_R_QBPC_BPD_R4_CTL_1         QBPC_BPD_R4_CTL_1;
        REG_R_QBPC_BPD_R4_CTL_2         QBPC_BPD_R4_CTL_2;
        REG_R_QBPC_BPD_R4_CTL_3         QBPC_BPD_R4_CTL_3;
        REG_R_QBPC_BPD_R4_CTL_4         QBPC_BPD_R4_CTL_4;
        REG_R_QBPC_BPD_R4_CTL_5         QBPC_BPD_R4_CTL_5;
        REG_R_QBPC_BPD_R5_CTL_1         QBPC_BPD_R5_CTL_1;
        REG_R_QBPC_SPARE                QBPC_SPARE;
};

/**
 * Mediatek camera qrm tuning setting
 * All the member of this structure are confidential
 */
struct mtk_cam_uapi_regmap_raw_qrm {
        REG_R_QRM_GEN_CTL       QRM_GEN_CTL;
        REG_R_QRM_GPE_CTL1      QRM_GPE_CTL1;
        REG_R_QRM_GPE_CTL2      QRM_GPE_CTL2;
        REG_R_QRM_GPE_CTL3      QRM_GPE_CTL3;
        REG_R_QRM_OBC1          QRM_OBC1;
        REG_R_QRM_OBC2          QRM_OBC2;
        REG_R_QRM_OBC3          QRM_OBC3;
        REG_R_QRM_WBG1          QRM_WBG1;
        REG_R_QRM_WBG2          QRM_WBG2;
        REG_R_QRM_WBG3          QRM_WBG3;
        REG_R_QRM_WBG4          QRM_WBG4;
        REG_R_QRM_SPARE         QRM_SPARE;
};

/**
 * Mediatek camera rgbwm tuning setting
 * All the member of this structure are confidential
 */
struct mtk_cam_uapi_regmap_raw_rgbwm {
        REG_R_RGBWM_GEN_CTL     RGBWM_GEN_CTL;
        REG_R_RGBWM_LUM_CNV_1   RGBWM_LUM_CNV_1;
        REG_R_RGBWM_LUM_CNV_2   RGBWM_LUM_CNV_2;
        REG_R_RGBWM_SPARE       RGBWM_SPARE;
};

/**
 * Mediatek camera rnr tuning setting
 * All the member of this structure are confidential
 */
struct mtk_cam_uapi_regmap_raw_rnr {
        REG_R_RNR_NR_TH0        RNR_NR_TH0;
        REG_R_RNR_NR_TH1        RNR_NR_TH1;
        REG_R_RNR_VST_PT00      RNR_VST_PT00;
        REG_R_RNR_VST_PT01      RNR_VST_PT01;
        REG_R_RNR_VST_PT02      RNR_VST_PT02;
        REG_R_RNR_VST_PT03      RNR_VST_PT03;
        REG_R_RNR_VST_PT04      RNR_VST_PT04;
        REG_R_RNR_VST_PT05      RNR_VST_PT05;
        REG_R_RNR_VST_PT06      RNR_VST_PT06;
        REG_R_RNR_VST_PT07      RNR_VST_PT07;
        REG_R_RNR_VST_PT08      RNR_VST_PT08;
        REG_R_RNR_VST_PT09      RNR_VST_PT09;
        REG_R_RNR_VST_PT10      RNR_VST_PT10;
        REG_R_RNR_VST_PT11      RNR_VST_PT11;
        REG_R_RNR_VST_PT12      RNR_VST_PT12;
        REG_R_RNR_VST_PT13      RNR_VST_PT13;
        REG_R_RNR_VST_PT14      RNR_VST_PT14;
        REG_R_RNR_VST_PT15      RNR_VST_PT15;
        REG_R_RNR_VST_PT16      RNR_VST_PT16;
        REG_R_RNR_IVST_PT00     RNR_IVST_PT00;
        REG_R_RNR_IVST_PT01     RNR_IVST_PT01;
        REG_R_RNR_IVST_PT02     RNR_IVST_PT02;
        REG_R_RNR_IVST_PT03     RNR_IVST_PT03;
        REG_R_RNR_IVST_PT04     RNR_IVST_PT04;
        REG_R_RNR_IVST_PT05     RNR_IVST_PT05;
        REG_R_RNR_IVST_PT06     RNR_IVST_PT06;
        REG_R_RNR_IVST_PT07     RNR_IVST_PT07;
        REG_R_RNR_IVST_PT08     RNR_IVST_PT08;
        REG_R_RNR_IVST_PT09     RNR_IVST_PT09;
        REG_R_RNR_VST_SLP00     RNR_VST_SLP00;
        REG_R_RNR_VST_SLP01     RNR_VST_SLP01;
        REG_R_RNR_VST_SLP02     RNR_VST_SLP02;
        REG_R_RNR_VST_SLP03     RNR_VST_SLP03;
        REG_R_RNR_VST_SLP04     RNR_VST_SLP04;
        REG_R_RNR_VST_SLP05     RNR_VST_SLP05;
        REG_R_RNR_VST_SLP06     RNR_VST_SLP06;
        REG_R_RNR_VST_SLP07     RNR_VST_SLP07;
        REG_R_RNR_VST_SLP08     RNR_VST_SLP08;
        REG_R_RNR_VST_SLP09     RNR_VST_SLP09;
        REG_R_RNR_VST_SLP10     RNR_VST_SLP10;
        REG_R_RNR_VST_SLP11     RNR_VST_SLP11;
        REG_R_RNR_VST_SLP12     RNR_VST_SLP12;
        REG_R_RNR_VST_SLP13     RNR_VST_SLP13;
        REG_R_RNR_VST_SLP14     RNR_VST_SLP14;
        REG_R_RNR_VST_SLP15     RNR_VST_SLP15;
        REG_R_RNR_STR_LUT00     RNR_STR_LUT00;
        REG_R_RNR_STR_LUT01     RNR_STR_LUT01;
        REG_R_RNR_STR_LUT02     RNR_STR_LUT02;
        REG_R_RNR_STR_LUT03     RNR_STR_LUT03;
        REG_R_RNR_STR_LUT04     RNR_STR_LUT04;
        REG_R_RNR_STR_LUT05     RNR_STR_LUT05;
        REG_R_RNR_STR_LUT06     RNR_STR_LUT06;
        REG_R_RNR_STR_LUT07     RNR_STR_LUT07;
        REG_R_RNR_STR_LUT08     RNR_STR_LUT08;
        REG_R_RNR_STR_LUT10     RNR_STR_LUT10;
        REG_R_RNR_STR_LUT11     RNR_STR_LUT11;
        REG_R_RNR_STR_LUT12     RNR_STR_LUT12;
        REG_R_RNR_STR_LUT13     RNR_STR_LUT13;
        REG_R_RNR_STR_LUT14     RNR_STR_LUT14;
        REG_R_RNR_STR_LUT15     RNR_STR_LUT15;
        REG_R_RNR_STR_LUT16     RNR_STR_LUT16;
        REG_R_RNR_STR_LUT17     RNR_STR_LUT17;
        REG_R_RNR_STR_LUT18     RNR_STR_LUT18;
        REG_R_RNR_STR_LUT20     RNR_STR_LUT20;
        REG_R_RNR_STR_LUT21     RNR_STR_LUT21;
        REG_R_RNR_STR_LUT22     RNR_STR_LUT22;
        REG_R_RNR_STR_LUT23     RNR_STR_LUT23;
        REG_R_RNR_STR_LUT24     RNR_STR_LUT24;
        REG_R_RNR_STR_LUT25     RNR_STR_LUT25;
        REG_R_RNR_STR_LUT26     RNR_STR_LUT26;
        REG_R_RNR_STR_LUT27     RNR_STR_LUT27;
        REG_R_RNR_STR_LUT28     RNR_STR_LUT28;
        REG_R_RNR_STR_LUT30     RNR_STR_LUT30;
        REG_R_RNR_STR_LUT31     RNR_STR_LUT31;
        REG_R_RNR_STR_LUT32     RNR_STR_LUT32;
        REG_R_RNR_STR_LUT33     RNR_STR_LUT33;
        REG_R_RNR_STR_LUT34     RNR_STR_LUT34;
        REG_R_RNR_STR_LUT35     RNR_STR_LUT35;
        REG_R_RNR_STR_LUT36     RNR_STR_LUT36;
        REG_R_RNR_STR_LUT37     RNR_STR_LUT37;
        REG_R_RNR_STR_LUT38     RNR_STR_LUT38;
        REG_R_RNR_STR_LUT40     RNR_STR_LUT40;
        REG_R_RNR_STR_LUT41     RNR_STR_LUT41;
        REG_R_RNR_STR_LUT42     RNR_STR_LUT42;
        REG_R_RNR_STR_LUT43     RNR_STR_LUT43;
        REG_R_RNR_STR_LUT44     RNR_STR_LUT44;
        REG_R_RNR_STR_LUT45     RNR_STR_LUT45;
        REG_R_RNR_STR_LUT46     RNR_STR_LUT46;
        REG_R_RNR_STR_LUT47     RNR_STR_LUT47;
        REG_R_RNR_STR_LUT48     RNR_STR_LUT48;
};

#define MTK_CAM_UAPI_TCYS_GGM_LUT (256)
/**
 * Mediatek camera tcys tuning setting
 * All the member of this structure are confidential
 */
struct mtk_cam_uapi_regmap_raw_tcys {
        REG_R_TCYS_GGM_LUT      TCYS_GGM_LUT[MTK_CAM_UAPI_TCYS_GGM_LUT];
        REG_R_TCYS_GGM_CTRL     TCYS_GGM_CTRL;
};

/**
 * Mediatek camera tcy tuning setting
 * All the member of this structure are confidential
 */
struct mtk_cam_uapi_regmap_raw_tcy {
        REG_R_TCY_TC_G1         TCY_TC_G1;
        REG_R_TCY_TC_G2         TCY_TC_G2;
        REG_R_TCY_TC_G3         TCY_TC_G3;
        REG_R_TCY_TC_G4         TCY_TC_G4;
        REG_R_TCY_TC_G5         TCY_TC_G5;
        REG_R_TCY_TC_G6         TCY_TC_G6;
        REG_R_TCY_TC_G7         TCY_TC_G7;
        REG_R_TCY_TC_G8         TCY_TC_G8;
        REG_R_TCY_TC_G9         TCY_TC_G9;
        REG_R_TCY_TC_G10        TCY_TC_G10;
        REG_R_TCY_TC_G11        TCY_TC_G11;
        REG_R_TCY_TC_G12        TCY_TC_G12;
        REG_R_TCY_TC_G13        TCY_TC_G13;
        REG_R_TCY_TC_G14        TCY_TC_G14;
        REG_R_TCY_TC_G15        TCY_TC_G15;
        REG_R_TCY_TC_G16        TCY_TC_G16;
        REG_R_TCY_TC_G17        TCY_TC_G17;
        REG_R_TCY_TC_G18        TCY_TC_G18;
        REG_R_TCY_TC_G19        TCY_TC_G19;
        REG_R_TCY_TC_G20        TCY_TC_G20;
        REG_R_TCY_TC_G21        TCY_TC_G21;
        REG_R_TCY_TC_G22        TCY_TC_G22;
        REG_R_TCY_TC_G23        TCY_TC_G23;
        REG_R_TCY_TC_G24        TCY_TC_G24;
        REG_R_TCY_TC_G25        TCY_TC_G25;
        REG_R_TCY_TC_G26        TCY_TC_G26;
        REG_R_TCY_TC_G27        TCY_TC_G27;
        REG_R_TCY_TC_G28        TCY_TC_G28;
        REG_R_TCY_TC_G29        TCY_TC_G29;
        REG_R_TCY_TC_G30        TCY_TC_G30;
        REG_R_TCY_TC_G31        TCY_TC_G31;
        REG_R_TCY_TC_G32        TCY_TC_G32;
};

/**
 * Mediatek camera tsfs tuning setting
 * All the member of this structure are confidential
 */
struct mtk_cam_uapi_regmap_raw_tsfs {
        REG_R_TSFS_DGAIN        TSFS_DGAIN;
};

/**
 * This regmap is for the following version
 *
 * MTK_CAM_META_VERSION_MAJOR: 1
 * MTK_CAM_META_VERSION_MINOR: 5
 * MTK_CAM_META_PLATFORM_NAME: isp7s
 * MTK_CAM_META_CHIP_NAME: mt6985
 */


#endif /* AAA_AAAHAL_INCLUDE_PRIVATE_MT6985_CAMSYS_MTK_CAM_REG_USER_H_ */
