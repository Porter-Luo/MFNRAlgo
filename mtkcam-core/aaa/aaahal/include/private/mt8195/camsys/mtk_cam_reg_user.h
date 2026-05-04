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

#ifndef AAA_AAAHAL_INCLUDE_PRIVATE_MT8195_CAMSYS_MTK_CAM_REG_USER_H_
#define AAA_AAAHAL_INCLUDE_PRIVATE_MT8195_CAMSYS_MTK_CAM_REG_USER_H_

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
        REG_R_BPC_BPC_FUNC_CON          BPC_BPC_FUNC_CON;       /* 0x00000000 */
        REG_R_BPC_BPC_IN_TH_1           BPC_BPC_IN_TH_1;        /* 0x00000004 */
        REG_R_BPC_BPC_IN_TH_2           BPC_BPC_IN_TH_2;        /* 0x00000008 */
        REG_R_BPC_BPC_IN_TH_3           BPC_BPC_IN_TH_3;        /* 0x0000000C */
        REG_R_BPC_BPC_IN_TH_4           BPC_BPC_IN_TH_4;        /* 0x00000010 */
        REG_R_BPC_BPC_IN_TH_5           BPC_BPC_IN_TH_5;        /* 0x00000014 */
        REG_R_BPC_BPC_C_TH_1            BPC_BPC_C_TH_1;         /* 0x00000018 */
        REG_R_BPC_BPC_C_TH_2            BPC_BPC_C_TH_2;         /* 0x0000001C */
        REG_R_BPC_BPC_C_TH_3            BPC_BPC_C_TH_3;         /* 0x00000020 */
        REG_R_BPC_BPC_DET               BPC_BPC_DET;            /* 0x00000024 */
        REG_R_BPC_BPC_COR               BPC_BPC_COR;            /* 0x00000028 */
        REG_R_BPC_BPC_RANK              BPC_BPC_RANK;           /* 0x0000002C */
        REG_R_BPC_BPC_BLD_1             BPC_BPC_BLD_1;          /* 0x00000030 */
        REG_R_BPC_BPC_BLD_2             BPC_BPC_BLD_2;          /* 0x00000034 */
        REG_R_BPC_BPC_LL                BPC_BPC_LL;             /* 0x00000038 */
        REG_R_BPC_CT_CON                BPC_CT_CON;             /* 0x0000003C */
        REG_R_BPC_CT_BLD_1              BPC_CT_BLD_1;           /* 0x00000040 */
        REG_R_BPC_CT_BLD_2              BPC_CT_BLD_2;           /* 0x00000044 */
        REG_R_BPC_PDC_CON               BPC_PDC_CON;            /* 0x00000048 */
        REG_R_BPC_PDC_CUR_BI            BPC_PDC_CUR_BI;         /* 0x0000004C */
        REG_R_BPC_PDC_CUR_AG            BPC_PDC_CUR_AG;         /* 0x00000050 */
        REG_R_BPC_PDC_TH_N              BPC_PDC_TH_N;           /* 0x00000054 */
        REG_R_BPC_PDC_DIFF_TH_GR_1      BPC_PDC_DIFF_TH_GR_1;   /* 0x00000058 */
        REG_R_BPC_PDC_DIFF_TH_GR_2      BPC_PDC_DIFF_TH_GR_2;   /* 0x0000005C */
        REG_R_BPC_PDC_DIFF_TH_GR_3      BPC_PDC_DIFF_TH_GR_3;   /* 0x00000060 */
        REG_R_BPC_PDC_DIFF_TH_GB_1      BPC_PDC_DIFF_TH_GB_1;   /* 0x00000064 */
        REG_R_BPC_PDC_DIFF_TH_GB_2      BPC_PDC_DIFF_TH_GB_2;   /* 0x00000068 */
        REG_R_BPC_PDC_DIFF_TH_GB_3      BPC_PDC_DIFF_TH_GB_3;   /* 0x0000006C */
        REG_R_BPC_PDC_DIFF_TH_R_1       BPC_PDC_DIFF_TH_R_1;    /* 0x00000070 */
        REG_R_BPC_PDC_DIFF_TH_R_2       BPC_PDC_DIFF_TH_R_2;    /* 0x00000074 */
        REG_R_BPC_PDC_DIFF_TH_R_3       BPC_PDC_DIFF_TH_R_3;    /* 0x00000078 */
        REG_R_BPC_PDC_DIFF_TH_B_1       BPC_PDC_DIFF_TH_B_1;    /* 0x0000007C */
        REG_R_BPC_PDC_DIFF_TH_B_2       BPC_PDC_DIFF_TH_B_2;    /* 0x00000080 */
        REG_R_BPC_PDC_DIFF_TH_B_3       BPC_PDC_DIFF_TH_B_3;    /* 0x00000084 */
        REG_R_BPC_PDC_BLD_WT            BPC_PDC_BLD_WT;         /* 0x00000088 */
        REG_R_BPC_PDC_GAIN_G            BPC_PDC_GAIN_G;         /* 0x0000008C */
        REG_R_BPC_PDC_GAIN_RB           BPC_PDC_GAIN_RB;        /* 0x00000090 */
        REG_R_BPC_PDC_OS_TH             BPC_PDC_OS_TH;          /* 0x00000094 */
        REG_R_BPC_BPC_ZHDR_TUN          BPC_BPC_ZHDR_TUN;       /* 0x00000098 */
        REG_R_BPC_BPC_OBC_ZOFST         BPC_BPC_OBC_ZOFST;      /* 0x0000009C */
        REG_R_BPC_BPC_PD_EXC_CON        BPC_BPC_PD_EXC_CON;     /* 0x000000A0 */
        REG_R_BPC_BPC_AUX_MAP_FW        BPC_BPC_AUX_MAP_FW;     /* 0x000000A4 */
        REG_R_BPC_CT_RCCC_CT_FW         BPC_CT_RCCC_CT_FW;      /* 0x000000A8 */
        REG_R_BPC_PDC_CUR_AG_FW         BPC_PDC_CUR_AG_FW;      /* 0x000000AC */
        REG_R_BPC_BPC_ZHDR_CON_FW       BPC_BPC_ZHDR_CON_FW;    /* 0x000000B0 */
        REG_R_BPC_BPC_ZHDR_RMG_FW       BPC_BPC_ZHDR_RMG_FW;    /* 0x000000B4 */
        REG_R_BPC_BPC_OBC_OFST_R_FW     BPC_BPC_OBC_OFST_R_FW;  /* 0x000000B8 */
        REG_R_BPC_BPC_OBC_OFST_B_FW     BPC_BPC_OBC_OFST_B_FW;  /* 0x000000BC */
        REG_R_BPC_BPC_OBC_OFST_GR_FW    BPC_BPC_OBC_OFST_GR_FW; /* 0x000000C0 */
        REG_R_BPC_BPC_OBC_OFST_GB_FW    BPC_BPC_OBC_OFST_GB_FW; /* 0x000000C4 */
};

/**
 * Mediatek camera cac tuning setting
 * All the member of this structure are confidential
 */
struct mtk_cam_uapi_regmap_raw_cac {
        REG_R_CAC_SIZE                  CAC_SIZE;               /* 0x00000000 */
        REG_R_CAC_FULL_SIZE             CAC_FULL_SIZE;          /* 0x00000004 */
        REG_R_CAC_TBL_SIZE              CAC_TBL_SIZE;           /* 0x00000008 */
        REG_R_CAC_FULL_TBL_SIZE         CAC_FULL_TBL_SIZE;      /* 0x0000000C */
        REG_R_CAC_OFFSET                CAC_OFFSET;             /* 0x00000010 */
        REG_R_CAC_ATPG                  CAC_ATPG;               /* 0x00000014 */
        REG_R_CAC_TILE                  CAC_TILE;               /* 0x00000018 */
        REG_R_CAC_HW_CONFIG             CAC_HW_CONFIG;          /* 0x0000001C */
};

/**
 * Mediatek camera ccm tuning setting
 * All the member of this structure are confidential
 */
struct mtk_cam_uapi_regmap_raw_ccm {
        REG_R_CCM_CNV_1         CCM_CNV_1;      /* 0x00000000 */
        REG_R_CCM_CNV_2         CCM_CNV_2;      /* 0x00000004 */
        REG_R_CCM_CNV_3         CCM_CNV_3;      /* 0x00000008 */
        REG_R_CCM_CNV_4         CCM_CNV_4;      /* 0x0000000C */
        REG_R_CCM_CNV_5         CCM_CNV_5;      /* 0x00000010 */
        REG_R_CCM_CNV_6         CCM_CNV_6;      /* 0x00000014 */
        REG_R_CCM_CTRL          CCM_CTRL;       /* 0x00000018 */
        REG_R_CCM_CFC_CTRL1     CCM_CFC_CTRL1;  /* 0x0000001C */
        REG_R_CCM_CFC_CTRL2     CCM_CFC_CTRL2;  /* 0x00000020 */
};

/**
 * Mediatek camera dm tuning setting
 * All the member of this structure are confidential
 */
struct mtk_cam_uapi_regmap_raw_dm {
        REG_R_DM_INTP_CRS       DM_INTP_CRS;    /* 0x00000000 */
        REG_R_DM_INTP_NAT       DM_INTP_NAT;    /* 0x00000004 */
        REG_R_DM_INTP_AUG       DM_INTP_AUG;    /* 0x00000008 */
        REG_R_DM_LUMA_LUT1      DM_LUMA_LUT1;   /* 0x0000000C */
        REG_R_DM_LUMA_LUT2      DM_LUMA_LUT2;   /* 0x00000010 */
        REG_R_DM_SL_CTL         DM_SL_CTL;      /* 0x00000014 */
        REG_R_DM_HFTD_CTL       DM_HFTD_CTL;    /* 0x00000018 */
        REG_R_DM_NR_STR         DM_NR_STR;      /* 0x0000001C */
        REG_R_DM_NR_ACT         DM_NR_ACT;      /* 0x00000020 */
        REG_R_DM_HF_STR         DM_HF_STR;      /* 0x00000024 */
        REG_R_DM_HF_ACT1        DM_HF_ACT1;     /* 0x00000028 */
        REG_R_DM_HF_ACT2        DM_HF_ACT2;     /* 0x0000002C */
        REG_R_DM_CLIP           DM_CLIP;        /* 0x00000030 */
        REG_R_DM_DSB            DM_DSB;         /* 0x00000034 */
        REG_R_DM_P1_ACT         DM_P1_ACT;      /* 0x0000003C */
        REG_R_DM_LR_RAT         DM_LR_RAT;      /* 0x00000040 */
        REG_R_DM_HFTD_CTL2      DM_HFTD_CTL2;   /* 0x00000044 */
        REG_R_DM_EST_CTL        DM_EST_CTL;     /* 0x00000048 */
        REG_R_DM_SPARE_2        DM_SPARE_2;     /* 0x0000004C */
        REG_R_DM_SPARE_3        DM_SPARE_3;     /* 0x00000050 */
        REG_R_DM_INT_CTL        DM_INT_CTL;     /* 0x00000054 */
        REG_R_DM_EE             DM_EE;          /* 0x00000058 */
        REG_R_DM_LMT            DM_LMT;         /* 0x00000060 */
        REG_R_DM_RCCC           DM_RCCC;        /* 0x00000064 */
        REG_R_DM_HFD_1          DM_HFD_1;       /* 0x00000068 */
        REG_R_DM_HFD_2          DM_HFD_2;       /* 0x0000006C */
};

/**
 * Mediatek camera frz tuning setting
 * All the member of this structure are confidential
 */
struct mtk_cam_uapi_regmap_raw_frz {
        REG_R_FRZ_MODE_TH       FRZ_MODE_TH;    /* 0x00000020 */
        REG_R_FRZ_CL_MODE       FRZ_CL_MODE;    /* 0x00000024 */
        REG_R_FRZ_OBC_RB        FRZ_OBC_RB;     /* 0x00000028 */
        REG_R_FRZ_OBC_G         FRZ_OBC_G;      /* 0x0000002C */
        REG_R_FRZ_ZERO_OFST     FRZ_ZERO_OFST;  /* 0x00000030 */
        REG_R_FRZ_WB_RB         FRZ_WB_RB;      /* 0x00000034 */
        REG_R_FRZ_WB_G          FRZ_WB_G;       /* 0x00000038 */
        REG_R_FRZ_IWB_RB        FRZ_IWB_RB;     /* 0x0000003C */
        REG_R_FRZ_IWB_G         FRZ_IWB_G;      /* 0x00000040 */
};

/**
 * Mediatek camera fus tuning setting
 * All the member of this structure are confidential
 */
struct mtk_cam_uapi_regmap_raw_fus {
        REG_R_FUS_RATIO_AE      FUS_RATIO_AE;   /* 0x00000000 */
        REG_R_FUS_RATIO_AE2     FUS_RATIO_AE2;  /* 0x00000004 */
        REG_R_FUS_ALIGN         FUS_ALIGN;      /* 0x00000008 */
        REG_R_FUS_TUNE_1        FUS_TUNE_1;     /* 0x0000000C */
        REG_R_FUS_TUNE_2        FUS_TUNE_2;     /* 0x00000010 */
        REG_R_FUS_PFUS0         FUS_PFUS0;      /* 0x0000005C */
        REG_R_FUS_PFUS1         FUS_PFUS1;      /* 0x00000060 */
        REG_R_FUS_PFUS2         FUS_PFUS2;      /* 0x00000064 */
        REG_R_FUS_PFUS3         FUS_PFUS3;      /* 0x00000068 */
        REG_R_FUS_PFUS4         FUS_PFUS4;      /* 0x0000006C */
        REG_R_FUS_PFUS5         FUS_PFUS5;      /* 0x00000070 */
        REG_R_FUS_NR_TUNE_0     FUS_NR_TUNE_0;  /* 0x00000074 */
        REG_R_FUS_NR_NM_0       FUS_NR_NM_0;    /* 0x00000078 */
        REG_R_FUS_NR_TUNE_1     FUS_NR_TUNE_1;  /* 0x0000007C */
        REG_R_FUS_NR_NM_1       FUS_NR_NM_1;    /* 0x00000080 */
        REG_R_FUS_NR_TUNE_2     FUS_NR_TUNE_2;  /* 0x00000084 */
        REG_R_FUS_NR_NM_2       FUS_NR_NM_2;    /* 0x00000088 */
        REG_R_FUS_NR_TUNE_3     FUS_NR_TUNE_3;  /* 0x0000008C */
        REG_R_FUS_NR_NM_3       FUS_NR_NM_3;    /* 0x00000090 */
        REG_R_FUS_MO_TH_0       FUS_MO_TH_0;    /* 0x00000094 */
        REG_R_FUS_MO_TH_1       FUS_MO_TH_1;    /* 0x00000098 */
        REG_R_FUS_MO_TH_2       FUS_MO_TH_2;    /* 0x0000009C */
        REG_R_FUS_MO_TH_3       FUS_MO_TH_3;    /* 0x000000A0 */
        REG_R_FUS_MO_TH_4       FUS_MO_TH_4;    /* 0x000000A4 */
        REG_R_FUS_MO_TH_5       FUS_MO_TH_5;    /* 0x000000A8 */
        REG_R_FUS_MO_TH_6       FUS_MO_TH_6;    /* 0x000000AC */
        REG_R_FUS_MO_TH_7       FUS_MO_TH_7;    /* 0x000000B0 */
        REG_R_FUS_MO_TH_8       FUS_MO_TH_8;    /* 0x000000B4 */
        REG_R_FUS_MO_TH_9       FUS_MO_TH_9;    /* 0x000000B8 */
        REG_R_FUS_CONFIG        FUS_CONFIG;     /* 0x000000BC */
};

/**
 * Mediatek camera g2c tuning setting
 * All the member of this structure are confidential
 */
struct mtk_cam_uapi_regmap_raw_g2c {
        REG_R_G2C_CONV_0A               G2C_CONV_0A;    /* 0x00000000 */
        REG_R_G2C_CONV_0B               G2C_CONV_0B;    /* 0x00000004 */
        REG_R_G2C_CONV_1A               G2C_CONV_1A;    /* 0x00000008 */
        REG_R_G2C_CONV_1B               G2C_CONV_1B;    /* 0x0000000C */
        REG_R_G2C_CONV_2A               G2C_CONV_2A;    /* 0x00000010 */
        REG_R_G2C_CONV_2B               G2C_CONV_2B;    /* 0x00000014 */
};

#define MTK_CAM_UAPI_GGM_LUT (256)
/**
 * Mediatek camera ggm tuning setting
 * All the member of this structure are confidential
 */
struct mtk_cam_uapi_regmap_raw_ggm {
        REG_R_GGM_LUT           GGM_LUT[MTK_CAM_UAPI_GGM_LUT];
        /* 0x00000400..000003FC */
        REG_R_GGM_CTRL          GGM_CTRL;       /* 0x00000400 */
};

/**
 * Mediatek camera hlr tuning setting
 * All the member of this structure are confidential
 */
struct mtk_cam_uapi_regmap_raw_hlr {
        REG_R_HLR_EST_Y0        HLR_EST_Y0;     /* 0x00000000 */
        REG_R_HLR_EST_Y1        HLR_EST_Y1;     /* 0x00000004 */
        REG_R_HLR_EST_Y2        HLR_EST_Y2;     /* 0x00000008 */
        REG_R_HLR_EST_Y3        HLR_EST_Y3;     /* 0x0000000C */
        REG_R_HLR_EST_X0        HLR_EST_X0;     /* 0x00000010 */
        REG_R_HLR_EST_X1        HLR_EST_X1;     /* 0x00000014 */
        REG_R_HLR_EST_X2        HLR_EST_X2;     /* 0x00000018 */
        REG_R_HLR_EST_X3        HLR_EST_X3;     /* 0x0000001C */
        REG_R_HLR_EST_S0        HLR_EST_S0;     /* 0x00000020 */
        REG_R_HLR_EST_S1        HLR_EST_S1;     /* 0x00000024 */
        REG_R_HLR_EST_S2        HLR_EST_S2;     /* 0x00000028 */
        REG_R_HLR_LMG           HLR_LMG;        /* 0x0000002C */
        REG_R_HLR_PRT           HLR_PRT;        /* 0x00000030 */
        REG_R_HLR_CLP           HLR_CLP;        /* 0x00000034 */
        REG_R_HLR_EFCT          HLR_EFCT;       /* 0x00000038 */
        REG_R_HLR_EST_DYN       HLR_EST_DYN;    /* 0x0000003C */
        REG_R_HLR_LINK          HLR_LINK;       /* 0x00000040 */
};

/**
 * Mediatek camera lsc tuning setting
 * All the member of this structure are confidential
 */
struct mtk_cam_uapi_regmap_raw_lsc {
        REG_R_LSC_RATIO         LSC_RATIO;      /* 0x00000014 */
};

/**
 * Mediatek camera ltms tuning setting
 * All the member of this structure are confidential
 */
struct mtk_cam_uapi_regmap_raw_ltms {
        REG_R_LTMS_MAX_DIV              LTMS_MAX_DIV;           /* 0x00000024 */
        REG_R_LTMS_BLKHIST_LB           LTMS_BLKHIST_LB;        /* 0x000000CC */
        REG_R_LTMS_BLKHIST_MB           LTMS_BLKHIST_MB;        /* 0x000000D0 */
        REG_R_LTMS_BLKHIST_UB           LTMS_BLKHIST_UB;        /* 0x000000D4 */
        REG_R_LTMS_BLKHIST_INT          LTMS_BLKHIST_INT;       /* 0x000000D8 */
        REG_R_LTMS_CLIP_TH_CAL          LTMS_CLIP_TH_CAL;       /* 0x000000E8 */
        REG_R_LTMS_CLIP_TH_LB           LTMS_CLIP_TH_LB;        /* 0x000000EC */
        REG_R_LTMS_CLIP_TH_HB           LTMS_CLIP_TH_HB;        /* 0x000000F0 */
        REG_R_LTMS_GLBHIST_INT          LTMS_GLBHIST_INT;       /* 0x000000F4 */
};

#define MTK_CAM_UAPI_LTM_CURVE_SIZE_2 (1728)
#define MTK_CAM_UAPI_LTM_CLP_SIZE_2 (108)

/**
 * Mediatek camera ltm tuning setting
 * All the member of this structure are confidential
 */
struct mtk_cam_uapi_regmap_raw_ltm {
        REG_R_LTM_CTRL          LTM_CTRL;               /* 0x00000000 */
        REG_R_LTM_BLK_NUM       LTM_BLK_NUM;            /* 0x00000004 */
        REG_R_LTM_MAX_DIV       LTM_MAX_DIV;            /* 0x00000014 */
        REG_R_LTM_CLIP          LTM_CLIP;               /* 0x0000001C */
        REG_R_LTM_CFG           LTM_CFG;                /* 0x00000034 */
        REG_R_LTM_CLIP_TH       LTM_CLIP_TH;            /* 0x0000009C */
        REG_R_LTM_GAIN_MAP      LTM_GAIN_MAP;           /* 0x000000A0 */
        REG_R_LTM_CVNODE_GRP0   LTM_CVNODE_GRP0;        /* 0x000000A4 */
        REG_R_LTM_CVNODE_GRP1   LTM_CVNODE_GRP1;        /* 0x000000A8 */
        REG_R_LTM_CVNODE_GRP2   LTM_CVNODE_GRP2;        /* 0x000000AC */
        REG_R_LTM_CVNODE_GRP3   LTM_CVNODE_GRP3;        /* 0x000000B0 */
        REG_R_LTM_CVNODE_GRP4   LTM_CVNODE_GRP4;        /* 0x000000B4 */
        REG_R_LTM_CVNODE_GRP5   LTM_CVNODE_GRP5;        /* 0x000000B8 */
        REG_R_LTM_CVNODE_GRP6   LTM_CVNODE_GRP6;        /* 0x000000BC */
        REG_R_LTM_CVNODE_GRP7   LTM_CVNODE_GRP7;        /* 0x000000C0 */
        REG_R_LTM_CVNODE_GRP8   LTM_CVNODE_GRP8;        /* 0x000000C4 */
        REG_R_LTM_CVNODE_GRP9   LTM_CVNODE_GRP9;        /* 0x000000C8 */
        REG_R_LTM_CVNODE_GRP10  LTM_CVNODE_GRP10;       /* 0x000000CC */
        REG_R_LTM_CVNODE_GRP11  LTM_CVNODE_GRP11;       /* 0x000000D0 */
        REG_R_LTM_CVNODE_GRP12  LTM_CVNODE_GRP12;       /* 0x000000D4 */
        REG_R_LTM_CVNODE_GRP13  LTM_CVNODE_GRP13;       /* 0x000000D8 */
        REG_R_LTM_CVNODE_GRP14  LTM_CVNODE_GRP14;       /* 0x000000DC */
        REG_R_LTM_CVNODE_GRP15  LTM_CVNODE_GRP15;       /* 0x000000E0 */
        REG_R_LTM_CVNODE_GRP16  LTM_CVNODE_GRP16;       /* 0x000000E4 */
        REG_R_LTM_OUT_STR       LTM_OUT_STR;            /* 0x000000E8 */
        REG_R_LTM_ACT_WIN_X     LTM_ACT_WIN_X;          /* 0x00000110 */
        REG_R_LTM_ACT_WIN_Y     LTM_ACT_WIN_Y;          /* 0x00000114 */
        REG_R_LTMTC_CURVE       LTMTC_CURVE[MTK_CAM_UAPI_LTM_CURVE_SIZE_2];
        /* 0x00003D00..000057FC */
        REG_R_LTMTC_CLP         LTMTC_CLP[MTK_CAM_UAPI_LTM_CLP_SIZE_2];
        /* 0x00005800..000059AC */
};

/**
 * Mediatek camera obc tuning setting
 * All the member of this structure are confidential
 */
struct mtk_cam_uapi_regmap_raw_obc {
        REG_R_OBC_DBS           OBC_DBS;        /* 0x00000004 */
        REG_R_OBC_GRAY_BLD_0    OBC_GRAY_BLD_0; /* 0x00000008 */
        REG_R_OBC_GRAY_BLD_1    OBC_GRAY_BLD_1; /* 0x0000000C */
        REG_R_OBC_WBG_RB        OBC_WBG_RB;     /* 0x00000010 */
        REG_R_OBC_WBG_G         OBC_WBG_G;      /* 0x00000014 */
        REG_R_OBC_WBIG_RB       OBC_WBIG_RB;    /* 0x00000018 */
        REG_R_OBC_WBIG_G        OBC_WBIG_G;     /* 0x0000001C */
        REG_R_OBC_OBG_RB        OBC_OBG_RB;     /* 0x00000020 */
        REG_R_OBC_OBG_G         OBC_OBG_G;      /* 0x00000024 */
        REG_R_OBC_OFFSET_R      OBC_OFFSET_R;   /* 0x00000028 */
        REG_R_OBC_OFFSET_GR     OBC_OFFSET_GR;  /* 0x0000002C */
        REG_R_OBC_OFFSET_GB     OBC_OFFSET_GB;  /* 0x00000030 */
        REG_R_OBC_OFFSET_B      OBC_OFFSET_B;   /* 0x00000034 */
};

/**
 * Mediatek camera tcy tuning setting
 * All the member of this structure are confidential
 */
struct mtk_cam_uapi_regmap_raw_tcy {
        REG_R_TCY_TC_G1         TCY_TC_G1;      /* 0x00000000 */
        REG_R_TCY_TC_G2         TCY_TC_G2;      /* 0x00000004 */
        REG_R_TCY_TC_G3         TCY_TC_G3;      /* 0x00000008 */
        REG_R_TCY_TC_G4         TCY_TC_G4;      /* 0x0000000C */
        REG_R_TCY_TC_G5         TCY_TC_G5;      /* 0x00000010 */
        REG_R_TCY_TC_G6         TCY_TC_G6;      /* 0x00000014 */
        REG_R_TCY_TC_G7         TCY_TC_G7;      /* 0x00000018 */
        REG_R_TCY_TC_G8         TCY_TC_G8;      /* 0x0000001C */
        REG_R_TCY_TC_G9         TCY_TC_G9;      /* 0x00000020 */
        REG_R_TCY_TC_G10        TCY_TC_G10;     /* 0x00000024 */
        REG_R_TCY_TC_G11        TCY_TC_G11;     /* 0x00000028 */
        REG_R_TCY_TC_G12        TCY_TC_G12;     /* 0x0000002C */
        REG_R_TCY_TC_G13        TCY_TC_G13;     /* 0x00000030 */
        REG_R_TCY_TC_G14        TCY_TC_G14;     /* 0x00000034 */
        REG_R_TCY_TC_G15        TCY_TC_G15;     /* 0x00000038 */
        REG_R_TCY_TC_G16        TCY_TC_G16;     /* 0x0000003C */
        REG_R_TCY_TC_G17        TCY_TC_G17;     /* 0x00000040 */
        REG_R_TCY_TC_G18        TCY_TC_G18;     /* 0x00000044 */
        REG_R_TCY_TC_G19        TCY_TC_G19;     /* 0x00000048 */
        REG_R_TCY_TC_G20        TCY_TC_G20;     /* 0x0000004C */
        REG_R_TCY_TC_G21        TCY_TC_G21;     /* 0x00000050 */
        REG_R_TCY_TC_G22        TCY_TC_G22;     /* 0x00000054 */
        REG_R_TCY_TC_G23        TCY_TC_G23;     /* 0x00000058 */
        REG_R_TCY_TC_G24        TCY_TC_G24;     /* 0x0000005C */
        REG_R_TCY_TC_G25        TCY_TC_G25;     /* 0x00000060 */
        REG_R_TCY_TC_G26        TCY_TC_G26;     /* 0x00000064 */
        REG_R_TCY_TC_G27        TCY_TC_G27;     /* 0x00000068 */
        REG_R_TCY_TC_G28        TCY_TC_G28;     /* 0x0000006C */
        REG_R_TCY_TC_G29        TCY_TC_G29;     /* 0x00000070 */
        REG_R_TCY_TC_G30        TCY_TC_G30;     /* 0x00000074 */
        REG_R_TCY_TC_G31        TCY_TC_G31;     /* 0x00000078 */
        REG_R_TCY_TC_G32        TCY_TC_G32;     /* 0x0000007C */
        REG_R_TCY_GAIN          TCY_GAIN;       /* 0x00000080 */
};

/**
 * Mediatek camera tsfs tuning setting
 * All the member of this structure are confidential
 */
struct mtk_cam_uapi_regmap_raw_tsfs {
        REG_R_TSFS_DGAIN        TSFS_DGAIN;     /* 0x0000001C */
};


/**
 * This regmap is for the following version
 *
 * MTK_CAM_META_VERSION_MAJOR: 2
 * MTK_CAM_META_VERSION_MINOR: 15
 * MTK_CAM_META_PLATFORM_NAME: isp70
 * MTK_CAM_META_CHIP_NAME: mt8195
 */


#endif /* AAA_AAAHAL_INCLUDE_PRIVATE_MT8195_CAMSYS_MTK_CAM_REG_USER_H_ */
