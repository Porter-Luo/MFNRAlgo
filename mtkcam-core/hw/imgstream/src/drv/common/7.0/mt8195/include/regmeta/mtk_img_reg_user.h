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

#ifndef HW_IMGSTREAM_SRC_DRV_COMMON_7_0_MT8195_INCLUDE_REGMETA_MTK_IMG_REG_USER_H_
#define HW_IMGSTREAM_SRC_DRV_COMMON_7_0_MT8195_INCLUDE_REGMETA_MTK_IMG_REG_USER_H_

#include <cam_raw_register.h>

/**
 * Mediatek camera aks tuning setting
 * All the member of this structure are confidential
 */
struct mtk_img_uapi_regmap_raw_aks {
    REG_R_AKS_TUNING
        AKS_TUNING;                                             /* 0x00000000 */
    REG_R_AKS_CTRL
        AKS_CTRL;                                               /* 0x00000004 */
    REG_R_AKS_SIZE
        AKS_SIZE;                                               /* 0x00000008 */
    REG_R_AKS_DEBUG
        AKS_DEBUG;                                              /* 0x0000000C */
};

/**
 * Mediatek camera bpc tuning setting
 * All the member of this structure are confidential
 */
struct mtk_img_uapi_regmap_raw_bpc {
    REG_R_BPC_BPC_FUNC_CON
        BPC_BPC_FUNC_CON;                                       /* 0x00000000 */
    REG_R_BPC_BPC_IN_TH_1
        BPC_BPC_IN_TH_1;                                        /* 0x00000004 */
    REG_R_BPC_BPC_IN_TH_2
        BPC_BPC_IN_TH_2;                                        /* 0x00000008 */
    REG_R_BPC_BPC_IN_TH_3
        BPC_BPC_IN_TH_3;                                        /* 0x0000000C */
    REG_R_BPC_BPC_IN_TH_4
        BPC_BPC_IN_TH_4;                                        /* 0x00000010 */
    REG_R_BPC_BPC_IN_TH_5
        BPC_BPC_IN_TH_5;                                        /* 0x00000014 */
    REG_R_BPC_BPC_C_TH_1
        BPC_BPC_C_TH_1;                                         /* 0x00000018 */
    REG_R_BPC_BPC_C_TH_2
        BPC_BPC_C_TH_2;                                         /* 0x0000001C */
    REG_R_BPC_BPC_C_TH_3
        BPC_BPC_C_TH_3;                                         /* 0x00000020 */
    REG_R_BPC_BPC_DET
        BPC_BPC_DET;                                            /* 0x00000024 */
    REG_R_BPC_BPC_COR
        BPC_BPC_COR;                                            /* 0x00000028 */
    REG_R_BPC_BPC_RANK
        BPC_BPC_RANK;                                           /* 0x0000002C */
    REG_R_BPC_BPC_BLD_1
        BPC_BPC_BLD_1;                                          /* 0x00000030 */
    REG_R_BPC_BPC_BLD_2
        BPC_BPC_BLD_2;                                          /* 0x00000034 */
    REG_R_BPC_BPC_LL
        BPC_BPC_LL;                                             /* 0x00000038 */
    REG_R_BPC_CT_CON
        BPC_CT_CON;                                             /* 0x0000003C */
    REG_R_BPC_CT_BLD_1
        BPC_CT_BLD_1;                                           /* 0x00000040 */
    REG_R_BPC_CT_BLD_2
        BPC_CT_BLD_2;                                           /* 0x00000044 */
    REG_R_BPC_PDC_CON
        BPC_PDC_CON;                                            /* 0x00000048 */
    REG_R_BPC_PDC_CUR_BI
        BPC_PDC_CUR_BI;                                         /* 0x0000004C */
    REG_R_BPC_PDC_CUR_AG
        BPC_PDC_CUR_AG;                                         /* 0x00000050 */
    REG_R_BPC_PDC_TH_N
        BPC_PDC_TH_N;                                           /* 0x00000054 */
    REG_R_BPC_PDC_DIFF_TH_GR_1
        BPC_PDC_DIFF_TH_GR_1;                                   /* 0x00000058 */
    REG_R_BPC_PDC_DIFF_TH_GR_2
        BPC_PDC_DIFF_TH_GR_2;                                   /* 0x0000005C */
    REG_R_BPC_PDC_DIFF_TH_GR_3
        BPC_PDC_DIFF_TH_GR_3;                                   /* 0x00000060 */
    REG_R_BPC_PDC_DIFF_TH_GB_1
        BPC_PDC_DIFF_TH_GB_1;                                   /* 0x00000064 */
    REG_R_BPC_PDC_DIFF_TH_GB_2
        BPC_PDC_DIFF_TH_GB_2;                                   /* 0x00000068 */
    REG_R_BPC_PDC_DIFF_TH_GB_3
        BPC_PDC_DIFF_TH_GB_3;                                   /* 0x0000006C */
    REG_R_BPC_PDC_DIFF_TH_R_1
        BPC_PDC_DIFF_TH_R_1;                                    /* 0x00000070 */
    REG_R_BPC_PDC_DIFF_TH_R_2
        BPC_PDC_DIFF_TH_R_2;                                    /* 0x00000074 */
    REG_R_BPC_PDC_DIFF_TH_R_3
        BPC_PDC_DIFF_TH_R_3;                                    /* 0x00000078 */
    REG_R_BPC_PDC_DIFF_TH_B_1
        BPC_PDC_DIFF_TH_B_1;                                    /* 0x0000007C */
    REG_R_BPC_PDC_DIFF_TH_B_2
        BPC_PDC_DIFF_TH_B_2;                                    /* 0x00000080 */
    REG_R_BPC_PDC_DIFF_TH_B_3
        BPC_PDC_DIFF_TH_B_3;                                    /* 0x00000084 */
    REG_R_BPC_PDC_BLD_WT
        BPC_PDC_BLD_WT;                                         /* 0x00000088 */
    REG_R_BPC_PDC_GAIN_G
        BPC_PDC_GAIN_G;                                         /* 0x0000008C */
    REG_R_BPC_PDC_GAIN_RB
        BPC_PDC_GAIN_RB;                                        /* 0x00000090 */
    REG_R_BPC_PDC_OS_TH
        BPC_PDC_OS_TH;                                          /* 0x00000094 */
    REG_R_BPC_BPC_ZHDR_TUN
        BPC_BPC_ZHDR_TUN;                                       /* 0x00000098 */
    REG_R_BPC_BPC_OBC_ZOFST
        BPC_BPC_OBC_ZOFST;                                      /* 0x0000009C */
    REG_R_BPC_BPC_PD_EXC_CON
        BPC_BPC_PD_EXC_CON;                                     /* 0x000000A0 */
    REG_R_BPC_BPC_AUX_MAP_FW
        BPC_BPC_AUX_MAP_FW;                                     /* 0x000000A4 */
    REG_R_BPC_CT_RCCC_CT_FW
        BPC_CT_RCCC_CT_FW;                                      /* 0x000000A8 */
    REG_R_BPC_PDC_CUR_AG_FW
        BPC_PDC_CUR_AG_FW;                                      /* 0x000000AC */
    REG_R_BPC_BPC_ZHDR_CON_FW
        BPC_BPC_ZHDR_CON_FW;                                    /* 0x000000B0 */
    REG_R_BPC_BPC_ZHDR_RMG_FW
        BPC_BPC_ZHDR_RMG_FW;                                    /* 0x000000B4 */
    REG_R_BPC_BPC_OBC_OFST_R_FW
        BPC_BPC_OBC_OFST_R_FW;                                  /* 0x000000B8 */
    REG_R_BPC_BPC_OBC_OFST_B_FW
        BPC_BPC_OBC_OFST_B_FW;                                  /* 0x000000BC */
    REG_R_BPC_BPC_OBC_OFST_GR_FW
        BPC_BPC_OBC_OFST_GR_FW;                                 /* 0x000000C0 */
    REG_R_BPC_BPC_OBC_OFST_GB_FW
        BPC_BPC_OBC_OFST_GB_FW;                                 /* 0x000000C4 */
    REG_R_BPC_BPC_CON_TILE
        BPC_BPC_CON_TILE;                                       /* 0x000000C8 */
    REG_R_BPC_BPC_OFFSET_TILE
        BPC_BPC_OFFSET_TILE;                                    /* 0x000000CC */
    REG_R_BPC_BPC_SIZE_TILE
        BPC_BPC_SIZE_TILE;                                      /* 0x000000D0 */
    REG_R_BPC_BPC_DEBUG
        BPC_BPC_DEBUG;                                          /* 0x000000D4 */
};

/**
 * Mediatek camera c2g tuning setting
 * All the member of this structure are confidential
 */
struct mtk_img_uapi_regmap_raw_c2g {
    REG_R_C2G_CONV_0A
        C2G_CONV_0A;                                            /* 0x00000000 */
    REG_R_C2G_CONV_0B
        C2G_CONV_0B;                                            /* 0x00000004 */
    REG_R_C2G_CONV_1A
        C2G_CONV_1A;                                            /* 0x00000008 */
    REG_R_C2G_CONV_1B
        C2G_CONV_1B;                                            /* 0x0000000C */
    REG_R_C2G_CONV_2A
        C2G_CONV_2A;                                            /* 0x00000010 */
    REG_R_C2G_CONV_2B
        C2G_CONV_2B;                                            /* 0x00000014 */
};

/**
 * Mediatek camera cac tuning setting
 * All the member of this structure are confidential
 */
struct mtk_img_uapi_regmap_raw_cac {
    REG_R_CAC_SIZE
        CAC_SIZE;                                               /* 0x00000000 */
    REG_R_CAC_FULL_SIZE
        CAC_FULL_SIZE;                                          /* 0x00000004 */
    REG_R_CAC_TBL_SIZE
        CAC_TBL_SIZE;                                           /* 0x00000008 */
    REG_R_CAC_FULL_TBL_SIZE
        CAC_FULL_TBL_SIZE;                                      /* 0x0000000C */
    REG_R_CAC_OFFSET
        CAC_OFFSET;                                             /* 0x00000010 */
    REG_R_CAC_ATPG
        CAC_ATPG;                                               /* 0x00000014 */
    REG_R_CAC_TILE
        CAC_TILE;                                               /* 0x00000018 */
    REG_R_CAC_HW_CONFIG
        CAC_HW_CONFIG;                                          /* 0x0000001C */
};

/**
 * Mediatek camera ccm tuning setting
 * All the member of this structure are confidential
 */
struct mtk_img_uapi_regmap_raw_ccm {
    REG_R_CCM_CNV_1
        CCM_CNV_1;                                              /* 0x00000000 */
    REG_R_CCM_CNV_2
        CCM_CNV_2;                                              /* 0x00000004 */
    REG_R_CCM_CNV_3
        CCM_CNV_3;                                              /* 0x00000008 */
    REG_R_CCM_CNV_4
        CCM_CNV_4;                                              /* 0x0000000C */
    REG_R_CCM_CNV_5
        CCM_CNV_5;                                              /* 0x00000010 */
    REG_R_CCM_CNV_6
        CCM_CNV_6;                                              /* 0x00000014 */
    REG_R_CCM_CTRL
        CCM_CTRL;                                               /* 0x00000018 */
    REG_R_CCM_CFC_CTRL1
        CCM_CFC_CTRL1;                                          /* 0x0000001C */
    REG_R_CCM_CFC_CTRL2
        CCM_CFC_CTRL2;                                          /* 0x00000020 */
    REG_R_CCM_HLT_CY_T1
        CCM_HLT_CY_T1;                                          /* 0x00000024 */
    REG_R_CCM_HLT_CY_T2
        CCM_HLT_CY_T2;                                          /* 0x00000028 */
    REG_R_CCM_HLT_RB_T1
        CCM_HLT_RB_T1;                                          /* 0x0000002C */
    REG_R_CCM_HLT_RB_T2
        CCM_HLT_RB_T2;                                          /* 0x00000030 */
    REG_R_CCM_HLT_GN_T1
        CCM_HLT_GN_T1;                                          /* 0x00000034 */
    REG_R_CCM_HLT_GN_T2
        CCM_HLT_GN_T2;                                          /* 0x00000038 */
    REG_R_CCM_HLT_CY_S
        CCM_HLT_CY_S;                                           /* 0x0000003C */
    REG_R_CCM_HLT_RB_S
        CCM_HLT_RB_S;                                           /* 0x00000040 */
    REG_R_CCM_HLT_GN_S
        CCM_HLT_GN_S;                                           /* 0x00000044 */
    REG_R_CCM_HLT_CY_W
        CCM_HLT_CY_W;                                           /* 0x00000048 */
    REG_R_CCM_HLT_RB_W
        CCM_HLT_RB_W;                                           /* 0x0000004C */
    REG_R_CCM_HLT_GN_W
        CCM_HLT_GN_W;                                           /* 0x00000050 */
};

/**
 * Mediatek camera cnr tuning setting
 * All the member of this structure are confidential
 */
struct mtk_img_uapi_regmap_raw_cnr {
    REG_R_CNR_CNR_CTRL
        CNR_CNR_CTRL;                                           /* 0x00000000 */
    REG_R_CNR_CNR_YLUT1
        CNR_CNR_YLUT1;                                          /* 0x00000004 */
    REG_R_CNR_CNR_YLUT2
        CNR_CNR_YLUT2;                                          /* 0x00000008 */
    REG_R_CNR_CNR_YLUT3
        CNR_CNR_YLUT3;                                          /* 0x0000000C */
    REG_R_CNR_CNR_SLUT1
        CNR_CNR_SLUT1;                                          /* 0x00000010 */
    REG_R_CNR_CNR_SLUT2
        CNR_CNR_SLUT2;                                          /* 0x00000014 */
    REG_R_CNR_CNR_SLUT3
        CNR_CNR_SLUT3;                                          /* 0x00000018 */
    REG_R_CNR_CNR_RNG1
        CNR_CNR_RNG1;                                           /* 0x0000001C */
    REG_R_CNR_CNR_RNG2
        CNR_CNR_RNG2;                                           /* 0x00000020 */
    REG_R_CNR_CNR_STD1
        CNR_CNR_STD1;                                           /* 0x00000024 */
    REG_R_CNR_CNR_STD2
        CNR_CNR_STD2;                                           /* 0x00000028 */
    REG_R_CNR_CNR_LLUT1
        CNR_CNR_LLUT1;                                          /* 0x0000002C */
    REG_R_CNR_CNR_LLUT2
        CNR_CNR_LLUT2;                                          /* 0x00000030 */
    REG_R_CNR_CNR_LLUT3
        CNR_CNR_LLUT3;                                          /* 0x00000034 */
    REG_R_CNR_CNR_CBLD
        CNR_CNR_CBLD;                                           /* 0x00000038 */
    UINT32
        rsv_983C;                                               /* 0x0000003C */
    REG_R_CNR_CNR_MED1
        CNR_CNR_MED1;                                           /* 0x00000040 */
    REG_R_CNR_CNR_MED2
        CNR_CNR_MED2;                                           /* 0x00000044 */
    REG_R_CNR_CNR_MED3
        CNR_CNR_MED3;                                           /* 0x00000048 */
    REG_R_CNR_CNR_MED4
        CNR_CNR_MED4;                                           /* 0x0000004C */
    REG_R_CNR_CNR_MED5
        CNR_CNR_MED5;                                           /* 0x00000050 */
    REG_R_CNR_CNR_MED6
        CNR_CNR_MED6;                                           /* 0x00000054 */
    REG_R_CNR_CNR_MED7
        CNR_CNR_MED7;                                           /* 0x00000058 */
    REG_R_CNR_CNR_MED8
        CNR_CNR_MED8;                                           /* 0x0000005C */
    REG_R_CNR_CNR_MED9
        CNR_CNR_MED9;                                           /* 0x00000060 */
    REG_R_CNR_CNR_MED10
        CNR_CNR_MED10;                                          /* 0x00000064 */
    REG_R_CNR_CNR_MED11
        CNR_CNR_MED11;                                          /* 0x00000068 */
    REG_R_CNR_CNR_MED12
        CNR_CNR_MED12;                                          /* 0x0000006C */
    REG_R_CNR_CNR_MED13
        CNR_CNR_MED13;                                          /* 0x00000070 */
    REG_R_CNR_TILE_SIZE
        CNR_TILE_SIZE;                                          /* 0x00000074 */
    REG_R_CNR_CNR_RSV1
        CNR_CNR_RSV1;                                           /* 0x00000078 */
    REG_R_CNR_CNR_RSV2
        CNR_CNR_RSV2;                                           /* 0x0000007C */
    REG_R_CNR_CCR_CON
        CNR_CCR_CON;                                            /* 0x00000080 */
    REG_R_CNR_CCR_YLUT
        CNR_CCR_YLUT;                                           /* 0x00000084 */
    REG_R_CNR_CCR_UVLUT
        CNR_CCR_UVLUT;                                          /* 0x00000088 */
    REG_R_CNR_CCR_YLUT2
        CNR_CCR_YLUT2;                                          /* 0x0000008C */
    REG_R_CNR_CCR_SAT_CTRL
        CNR_CCR_SAT_CTRL;                                       /* 0x00000090 */
    REG_R_CNR_CCR_UVLUT_SP
        CNR_CCR_UVLUT_SP;                                       /* 0x00000094 */
    REG_R_CNR_CCR_HUE1
        CNR_CCR_HUE1;                                           /* 0x00000098 */
    REG_R_CNR_CCR_HUE2
        CNR_CCR_HUE2;                                           /* 0x0000009C */
    REG_R_CNR_CCR_HUE3
        CNR_CCR_HUE3;                                           /* 0x000000A0 */
    REG_R_CNR_CCR_L4LUT1
        CNR_CCR_L4LUT1;                                         /* 0x000000A4 */
    REG_R_CNR_CCR_L4LUT2
        CNR_CCR_L4LUT2;                                         /* 0x000000A8 */
    REG_R_CNR_CCR_L4LUT3
        CNR_CCR_L4LUT3;                                         /* 0x000000AC */
    UINT32
        rsv_98B0[4];                                  /* 0x000000B0..000000BF */
    REG_R_CNR_ABF_CON1
        CNR_ABF_CON1;                                           /* 0x000000C0 */
    REG_R_CNR_ABF_CON2
        CNR_ABF_CON2;                                           /* 0x000000C4 */
    REG_R_CNR_ABF_RCON
        CNR_ABF_RCON;                                           /* 0x000000C8 */
    REG_R_CNR_ABF_YLUT
        CNR_ABF_YLUT;                                           /* 0x000000CC */
    REG_R_CNR_ABF_CXLUT
        CNR_ABF_CXLUT;                                          /* 0x000000D0 */
    REG_R_CNR_ABF_CYLUT
        CNR_ABF_CYLUT;                                          /* 0x000000D4 */
    REG_R_CNR_ABF_YSP
        CNR_ABF_YSP;                                            /* 0x000000D8 */
    REG_R_CNR_ABF_CXSP
        CNR_ABF_CXSP;                                           /* 0x000000DC */
    REG_R_CNR_ABF_CYSP
        CNR_ABF_CYSP;                                           /* 0x000000E0 */
    REG_R_CNR_ABF_CLP
        CNR_ABF_CLP;                                            /* 0x000000E4 */
    REG_R_CNR_ABF_RSV1
        CNR_ABF_RSV1;                                           /* 0x000000E8 */
    UINT32
        rsv_98EC[17];                                 /* 0x000000EC..0000012F */
    REG_R_CNR_SLK_CEN
        CNR_SLK_CEN;                                            /* 0x00000130 */
    REG_R_CNR_SLK_RR_CON0
        CNR_SLK_RR_CON0;                                        /* 0x00000134 */
    REG_R_CNR_SLK_RR_CON1
        CNR_SLK_RR_CON1;                                        /* 0x00000138 */
    REG_R_CNR_SLK_GAIN
        CNR_SLK_GAIN;                                           /* 0x0000013C */
    REG_R_CNR_SLK_HRZ
        CNR_SLK_HRZ;                                            /* 0x00000140 */
    REG_R_CNR_SLK_VRZ
        CNR_SLK_VRZ;                                            /* 0x00000144 */
    REG_R_CNR_SLK_XOFF
        CNR_SLK_XOFF;                                           /* 0x00000148 */
    REG_R_CNR_SLK_YOFF
        CNR_SLK_YOFF;                                           /* 0x0000014C */
    REG_R_CNR_SLK_SLP_CON0
        CNR_SLK_SLP_CON0;                                       /* 0x00000150 */
    REG_R_CNR_SLK_SLP_CON1
        CNR_SLK_SLP_CON1;                                       /* 0x00000154 */
    REG_R_CNR_SLK_SLP_CON2
        CNR_SLK_SLP_CON2;                                       /* 0x00000158 */
    REG_R_CNR_SLK_SLP_CON3
        CNR_SLK_SLP_CON3;                                       /* 0x0000015C */
    REG_R_CNR_SLK_SIZE
        CNR_SLK_SIZE;                                           /* 0x00000160 */
    REG_R_CNR_SLK_ITUNE_CTRL
        CNR_SLK_ITUNE_CTRL;                                     /* 0x00000164 */
    REG_R_CNR_SLK_ITUNE_SIZE
        CNR_SLK_ITUNE_SIZE;                                     /* 0x00000168 */
    REG_R_CNR_CNR_ITUNE1
        CNR_CNR_ITUNE1;                                         /* 0x0000016C */
    REG_R_CNR_CNR_ITUNE2
        CNR_CNR_ITUNE2;                                         /* 0x00000170 */
};

/**
 * Mediatek camera dgn tuning setting
 * All the member of this structure are confidential
 */
struct mtk_img_uapi_regmap_raw_dgn {
    REG_R_DGN_GN0
        DGN_GN0;                                                /* 0x00000000 */
    REG_R_DGN_GN1
        DGN_GN1;                                                /* 0x00000004 */
    REG_R_DGN_GN2
        DGN_GN2;                                                /* 0x00000008 */
    REG_R_DGN_GN3
        DGN_GN3;                                                /* 0x0000000C */
    REG_R_DGN_LINK
        DGN_LINK;                                               /* 0x00000010 */
};

/**
 * Mediatek camera dm tuning setting
 * All the member of this structure are confidential
 */
struct mtk_img_uapi_regmap_raw_dm {
    REG_R_DM_INTP_CRS
        DM_INTP_CRS;                                            /* 0x00000000 */
    REG_R_DM_INTP_NAT
        DM_INTP_NAT;                                            /* 0x00000004 */
    REG_R_DM_INTP_AUG
        DM_INTP_AUG;                                            /* 0x00000008 */
    REG_R_DM_LUMA_LUT1
        DM_LUMA_LUT1;                                           /* 0x0000000C */
    REG_R_DM_LUMA_LUT2
        DM_LUMA_LUT2;                                           /* 0x00000010 */
    REG_R_DM_SL_CTL
        DM_SL_CTL;                                              /* 0x00000014 */
    REG_R_DM_HFTD_CTL
        DM_HFTD_CTL;                                            /* 0x00000018 */
    REG_R_DM_NR_STR
        DM_NR_STR;                                              /* 0x0000001C */
    REG_R_DM_NR_ACT
        DM_NR_ACT;                                              /* 0x00000020 */
    REG_R_DM_HF_STR
        DM_HF_STR;                                              /* 0x00000024 */
    REG_R_DM_HF_ACT1
        DM_HF_ACT1;                                             /* 0x00000028 */
    REG_R_DM_HF_ACT2
        DM_HF_ACT2;                                             /* 0x0000002C */
    REG_R_DM_CLIP
        DM_CLIP;                                                /* 0x00000030 */
    REG_R_DM_DSB
        DM_DSB;                                                 /* 0x00000034 */
    REG_R_DM_TILE_EDGE
        DM_TILE_EDGE;                                           /* 0x00000038 */
    REG_R_DM_P1_ACT
        DM_P1_ACT;                                              /* 0x0000003C */
    REG_R_DM_LR_RAT
        DM_LR_RAT;                                              /* 0x00000040 */
    REG_R_DM_HFTD_CTL2
        DM_HFTD_CTL2;                                           /* 0x00000044 */
    REG_R_DM_EST_CTL
        DM_EST_CTL;                                             /* 0x00000048 */
    REG_R_DM_SPARE_2
        DM_SPARE_2;                                             /* 0x0000004C */
    REG_R_DM_SPARE_3
        DM_SPARE_3;                                             /* 0x00000050 */
    REG_R_DM_INT_CTL
        DM_INT_CTL;                                             /* 0x00000054 */
    REG_R_DM_EE
        DM_EE;                                                  /* 0x00000058 */
    REG_R_DM_SPARE_1
        DM_SPARE_1;                                             /* 0x0000005C */
    REG_R_DM_LMT
        DM_LMT;                                                 /* 0x00000060 */
    REG_R_DM_RCCC
        DM_RCCC;                                                /* 0x00000064 */
    REG_R_DM_HFD_1
        DM_HFD_1;                                               /* 0x00000068 */
    REG_R_DM_HFD_2
        DM_HFD_2;                                               /* 0x0000006C */
    REG_R_DM_ITUNE
        DM_ITUNE;                                               /* 0x00000070 */
    REG_R_DM_SLK_CEN
        DM_SLK_CEN;                                             /* 0x00000074 */
    REG_R_DM_SLK_RR_CON0
        DM_SLK_RR_CON0;                                         /* 0x00000078 */
    REG_R_DM_SLK_RR_CON1
        DM_SLK_RR_CON1;                                         /* 0x0000007C */
    REG_R_DM_SLK_GAIN
        DM_SLK_GAIN;                                            /* 0x00000080 */
    REG_R_DM_SLK_HRZ
        DM_SLK_HRZ;                                             /* 0x00000084 */
    REG_R_DM_SLK_VRZ
        DM_SLK_VRZ;                                             /* 0x00000088 */
    REG_R_DM_SLK_XOFF
        DM_SLK_XOFF;                                            /* 0x0000008C */
    REG_R_DM_SLK_YOFF
        DM_SLK_YOFF;                                            /* 0x00000090 */
    REG_R_DM_SLK_SLP_CON0
        DM_SLK_SLP_CON0;                                        /* 0x00000094 */
    REG_R_DM_SLK_SLP_CON1
        DM_SLK_SLP_CON1;                                        /* 0x00000098 */
    REG_R_DM_SLK_SLP_CON2
        DM_SLK_SLP_CON2;                                        /* 0x0000009C */
    REG_R_DM_SLK_SLP_CON3
        DM_SLK_SLP_CON3;                                        /* 0x000000A0 */
    REG_R_DM_SLK_SIZE
        DM_SLK_SIZE;                                            /* 0x000000A4 */
    REG_R_DM_SLK_ITUNE_CTRL
        DM_SLK_ITUNE_CTRL;                                      /* 0x000000A8 */
    REG_R_DM_SLK_ITUNE_SIZE
        DM_SLK_ITUNE_SIZE;                                      /* 0x000000AC */
};

/**
 * Mediatek camera drzh2n tuning setting
 * All the member of this structure are confidential
 */
struct mtk_img_uapi_regmap_raw_drzh2n {
    REG_R_DRZH2N_CONTROL
        DRZH2N_CONTROL;                                         /* 0x00000000 */
    REG_R_DRZH2N_IN_IMG
        DRZH2N_IN_IMG;                                          /* 0x00000004 */
    REG_R_DRZH2N_OUT_IMG
        DRZH2N_OUT_IMG;                                         /* 0x00000008 */
    REG_R_DRZH2N_HORI_INT_OFST
        DRZH2N_HORI_INT_OFST;                                   /* 0x0000000C */
    REG_R_DRZH2N_HORI_SUB_OFST
        DRZH2N_HORI_SUB_OFST;                                   /* 0x00000010 */
    REG_R_DRZH2N_VERT_INT_OFST
        DRZH2N_VERT_INT_OFST;                                   /* 0x00000014 */
    REG_R_DRZH2N_VERT_SUB_OFST
        DRZH2N_VERT_SUB_OFST;                                   /* 0x00000018 */
    REG_R_DRZH2N_HORI_STEP
        DRZH2N_HORI_STEP;                                       /* 0x0000001C */
    REG_R_DRZH2N_VERT_STEP
        DRZH2N_VERT_STEP;                                       /* 0x00000020 */
    UINT32
        rsv_B024[7];                                  /* 0x00000024..0000003F */
    REG_R_DRZH2N_SHADOW_CTRL
        DRZH2N_SHADOW_CTRL;                                     /* 0x00000040 */
};

/**
 * Mediatek camera drzs8t tuning setting
 * All the member of this structure are confidential
 */
struct mtk_img_uapi_regmap_raw_drzs8t {
    REG_R_DRZS8T_CTL
        DRZS8T_CTL;                                             /* 0x00000000 */
    REG_R_DRZS8T_IN_IMG
        DRZS8T_IN_IMG;                                          /* 0x00000004 */
    REG_R_DRZS8T_OUT_IMG
        DRZS8T_OUT_IMG;                                         /* 0x00000008 */
    REG_R_DRZS8T_HORI_STEP
        DRZS8T_HORI_STEP;                                       /* 0x0000000C */
    REG_R_DRZS8T_VERT_STEP
        DRZS8T_VERT_STEP;                                       /* 0x00000010 */
    REG_R_DRZS8T_HORI_INT_OFST
        DRZS8T_HORI_INT_OFST;                                   /* 0x00000014 */
    REG_R_DRZS8T_HORI_SUB_OFST
        DRZS8T_HORI_SUB_OFST;                                   /* 0x00000018 */
    REG_R_DRZS8T_VERT_INT_OFST
        DRZS8T_VERT_INT_OFST;                                   /* 0x0000001C */
    REG_R_DRZS8T_VERT_SUB_OFST
        DRZS8T_VERT_SUB_OFST;                                   /* 0x00000020 */
    UINT32
        rsv_A764[5];                                  /* 0x00000024..00000037 */
    REG_R_DRZS8T_CMODEL_ONLY
        DRZS8T_CMODEL_ONLY;                                     /* 0x00000038 */
};

/**
 * Mediatek camera ee tuning setting
 * All the member of this structure are confidential
 */
struct mtk_img_uapi_regmap_raw_ee {
    REG_R_EE_CTRL
        EE_CTRL;                                                /* 0x00000000 */
    REG_R_EE_TOP_CTRL
        EE_TOP_CTRL;                                            /* 0x00000004 */
    REG_R_EE_BLND_CTRL_1
        EE_BLND_CTRL_1;                                         /* 0x00000008 */
    REG_R_EE_BLND_CTRL_2
        EE_BLND_CTRL_2;                                         /* 0x0000000C */
    REG_R_EE_CORE_CTRL
        EE_CORE_CTRL;                                           /* 0x00000010 */
    REG_R_EE_GN_CTRL_1
        EE_GN_CTRL_1;                                           /* 0x00000014 */
    REG_R_EE_LUMA_CTRL_1
        EE_LUMA_CTRL_1;                                         /* 0x00000018 */
    REG_R_EE_LUMA_CTRL_2
        EE_LUMA_CTRL_2;                                         /* 0x0000001C */
    REG_R_EE_LUMA_SLNK_CTRL
        EE_LUMA_SLNK_CTRL;                                      /* 0x00000020 */
    REG_R_EE_GLUT_CTRL_1
        EE_GLUT_CTRL_1;                                         /* 0x00000024 */
    REG_R_EE_GLUT_CTRL_2
        EE_GLUT_CTRL_2;                                         /* 0x00000028 */
    REG_R_EE_GLUT_CTRL_3
        EE_GLUT_CTRL_3;                                         /* 0x0000002C */
    REG_R_EE_GLUT_CTRL_4
        EE_GLUT_CTRL_4;                                         /* 0x00000030 */
    REG_R_EE_GLUT_CTRL_5
        EE_GLUT_CTRL_5;                                         /* 0x00000034 */
    REG_R_EE_GLUT_CTRL_6
        EE_GLUT_CTRL_6;                                         /* 0x00000038 */
    REG_R_EE_ARTIFACT_CTRL
        EE_ARTIFACT_CTRL;                                       /* 0x0000003C */
    REG_R_EE_CLIP_CTRL
        EE_CLIP_CTRL;                                           /* 0x00000040 */
    REG_R_EE_GN_CTRL_2
        EE_GN_CTRL_2;                                           /* 0x00000044 */
    REG_R_EE_ST_CTRL_1
        EE_ST_CTRL_1;                                           /* 0x00000048 */
    REG_R_EE_ST_CTRL_2
        EE_ST_CTRL_2;                                           /* 0x0000004C */
    REG_R_EE_CE_CTRL
        EE_CE_CTRL;                                             /* 0x00000050 */
    REG_R_EE_CE_SL_CTRL
        EE_CE_SL_CTRL;                                          /* 0x00000054 */
    REG_R_EE_CBOOST_CTRL_1
        EE_CBOOST_CTRL_1;                                       /* 0x00000058 */
    REG_R_EE_CBOOST_CTRL_2
        EE_CBOOST_CTRL_2;                                       /* 0x0000005C */
    REG_R_EE_PBC1_CTRL_0
        EE_PBC1_CTRL_0;                                         /* 0x00000060 */
    REG_R_EE_PBC1_CTRL_1
        EE_PBC1_CTRL_1;                                         /* 0x00000064 */
    REG_R_EE_PBC1_CTRL_2
        EE_PBC1_CTRL_2;                                         /* 0x00000068 */
    REG_R_EE_PBC1_CTRL_3
        EE_PBC1_CTRL_3;                                         /* 0x0000006C */
    REG_R_EE_PBC2_CTRL_0
        EE_PBC2_CTRL_0;                                         /* 0x00000070 */
    REG_R_EE_PBC2_CTRL_1
        EE_PBC2_CTRL_1;                                         /* 0x00000074 */
    REG_R_EE_PBC2_CTRL_2
        EE_PBC2_CTRL_2;                                         /* 0x00000078 */
    REG_R_EE_PBC2_CTRL_3
        EE_PBC2_CTRL_3;                                         /* 0x0000007C */
    REG_R_EE_PBC3_CTRL_0
        EE_PBC3_CTRL_0;                                         /* 0x00000080 */
    REG_R_EE_PBC3_CTRL_1
        EE_PBC3_CTRL_1;                                         /* 0x00000084 */
    REG_R_EE_PBC3_CTRL_2
        EE_PBC3_CTRL_2;                                         /* 0x00000088 */
    REG_R_EE_PBC3_CTRL_3
        EE_PBC3_CTRL_3;                                         /* 0x0000008C */
    REG_R_EE_SE_Y_SPECL_CTRL
        EE_SE_Y_SPECL_CTRL;                                     /* 0x00000090 */
    REG_R_EE_SE_EDGE_CTRL_1
        EE_SE_EDGE_CTRL_1;                                      /* 0x00000094 */
    REG_R_EE_SE_EDGE_CTRL_2
        EE_SE_EDGE_CTRL_2;                                      /* 0x00000098 */
    REG_R_EE_SE_CORE_CTRL_1
        EE_SE_CORE_CTRL_1;                                      /* 0x0000009C */
    REG_R_EE_SE_CORE_CTRL_2
        EE_SE_CORE_CTRL_2;                                      /* 0x000000A0 */
    REG_R_EE_CMODEL_ONLY_1
        EE_CMODEL_ONLY_1;                                       /* 0x000000A4 */
    REG_R_EE_SLK_CEN
        EE_SLK_CEN;                                             /* 0x000000A8 */
    REG_R_EE_SLK_RR_CON0
        EE_SLK_RR_CON0;                                         /* 0x000000AC */
    REG_R_EE_SLK_RR_CON1
        EE_SLK_RR_CON1;                                         /* 0x000000B0 */
    REG_R_EE_SLK_GAIN
        EE_SLK_GAIN;                                            /* 0x000000B4 */
    REG_R_EE_SLK_HRZ
        EE_SLK_HRZ;                                             /* 0x000000B8 */
    REG_R_EE_SLK_VRZ
        EE_SLK_VRZ;                                             /* 0x000000BC */
    REG_R_EE_SLK_XOFF
        EE_SLK_XOFF;                                            /* 0x000000C0 */
    REG_R_EE_SLK_YOFF
        EE_SLK_YOFF;                                            /* 0x000000C4 */
    REG_R_EE_SLK_SLP_CON0
        EE_SLK_SLP_CON0;                                        /* 0x000000C8 */
    REG_R_EE_SLK_SLP_CON1
        EE_SLK_SLP_CON1;                                        /* 0x000000CC */
    REG_R_EE_SLK_SLP_CON2
        EE_SLK_SLP_CON2;                                        /* 0x000000D0 */
    REG_R_EE_SLK_SLP_CON3
        EE_SLK_SLP_CON3;                                        /* 0x000000D4 */
    REG_R_EE_SLK_SIZE
        EE_SLK_SIZE;                                            /* 0x000000D8 */
    REG_R_EE_SLK_ITUNE_CTRL
        EE_SLK_ITUNE_CTRL;                                      /* 0x000000DC */
    REG_R_EE_SLK_ITUNE_SIZE
        EE_SLK_ITUNE_SIZE;                                      /* 0x000000E0 */
};

/**
 * Mediatek camera g2cx tuning setting
 * All the member of this structure are confidential
 */
struct mtk_img_uapi_regmap_raw_g2cx {
    REG_R_G2CX_CONV_0A
        G2CX_CONV_0A;                                           /* 0x00000000 */
    REG_R_G2CX_CONV_0B
        G2CX_CONV_0B;                                           /* 0x00000004 */
    REG_R_G2CX_CONV_1A
        G2CX_CONV_1A;                                           /* 0x00000008 */
    REG_R_G2CX_CONV_1B
        G2CX_CONV_1B;                                           /* 0x0000000C */
    REG_R_G2CX_CONV_2A
        G2CX_CONV_2A;                                           /* 0x00000010 */
    REG_R_G2CX_CONV_2B
        G2CX_CONV_2B;                                           /* 0x00000014 */
    REG_R_G2CX_SHADE_CON_1
        G2CX_SHADE_CON_1;                                       /* 0x00000018 */
    REG_R_G2CX_SHADE_CON_2
        G2CX_SHADE_CON_2;                                       /* 0x0000001C */
    REG_R_G2CX_SHADE_CON_3
        G2CX_SHADE_CON_3;                                       /* 0x00000020 */
    REG_R_G2CX_SHADE_TAR
        G2CX_SHADE_TAR;                                         /* 0x00000024 */
    REG_R_G2CX_SHADE_SP
        G2CX_SHADE_SP;                                          /* 0x00000028 */
};

/**
 * Mediatek camera ggm tuning setting
 * All the member of this structure are confidential
 */
struct mtk_img_uapi_regmap_raw_ggm {
    REG_R_GGM_LUT
        GGM_LUT[256];                                 /* 0x00000000..000003FC */
    REG_R_GGM_CTRL
        GGM_CTRL;                                               /* 0x00000400 */
};

/**
 * Mediatek camera hlr tuning setting
 * All the member of this structure are confidential
 */
struct mtk_img_uapi_regmap_raw_hlr {
    REG_R_HLR_EST_Y0
        HLR_EST_Y0;                                             /* 0x00000000 */
    REG_R_HLR_EST_Y1
        HLR_EST_Y1;                                             /* 0x00000004 */
    REG_R_HLR_EST_Y2
        HLR_EST_Y2;                                             /* 0x00000008 */
    REG_R_HLR_EST_Y3
        HLR_EST_Y3;                                             /* 0x0000000C */
    REG_R_HLR_EST_X0
        HLR_EST_X0;                                             /* 0x00000010 */
    REG_R_HLR_EST_X1
        HLR_EST_X1;                                             /* 0x00000014 */
    REG_R_HLR_EST_X2
        HLR_EST_X2;                                             /* 0x00000018 */
    REG_R_HLR_EST_X3
        HLR_EST_X3;                                             /* 0x0000001C */
    REG_R_HLR_EST_S0
        HLR_EST_S0;                                             /* 0x00000020 */
    REG_R_HLR_EST_S1
        HLR_EST_S1;                                             /* 0x00000024 */
    REG_R_HLR_EST_S2
        HLR_EST_S2;                                             /* 0x00000028 */
    REG_R_HLR_LMG
        HLR_LMG;                                                /* 0x0000002C */
    REG_R_HLR_PRT
        HLR_PRT;                                                /* 0x00000030 */
    REG_R_HLR_CLP
        HLR_CLP;                                                /* 0x00000034 */
    REG_R_HLR_EFCT
        HLR_EFCT;                                               /* 0x00000038 */
    REG_R_HLR_EST_DYN
        HLR_EST_DYN;                                            /* 0x0000003C */
    REG_R_HLR_LINK
        HLR_LINK;                                               /* 0x00000040 */
    REG_R_HLR_CTL
        HLR_CTL;                                                /* 0x00000044 */
    REG_R_HLR_CTL2
        HLR_CTL2;                                               /* 0x00000048 */
};

/**
 * Mediatek camera iggm tuning setting
 * All the member of this structure are confidential
 */
struct mtk_img_uapi_regmap_raw_iggm {
    REG_R_IGGM_LUT
        IGGM_LUT[256];                                /* 0x00000000..000003FC */
    REG_R_IGGM_CTRL
        IGGM_CTRL;                                              /* 0x00000400 */
};

/**
 * Mediatek camera lsc tuning setting
 * All the member of this structure are confidential
 */
struct mtk_img_uapi_regmap_raw_lsc {
    REG_R_LSC_CTL1
        LSC_CTL1;                                               /* 0x00000000 */
    REG_R_LSC_CTL2
        LSC_CTL2;                                               /* 0x00000004 */
    REG_R_LSC_CTL3
        LSC_CTL3;                                               /* 0x00000008 */
    REG_R_LSC_LBLOCK
        LSC_LBLOCK;                                             /* 0x0000000C */
    REG_R_LSC_FBLOCK
        LSC_FBLOCK;                                             /* 0x00000010 */
    REG_R_LSC_RATIO
        LSC_RATIO;                                              /* 0x00000014 */
    REG_R_LSC_TPIPE_OFST
        LSC_TPIPE_OFST;                                         /* 0x00000018 */
    REG_R_LSC_TPIPE_SIZE
        LSC_TPIPE_SIZE;                                         /* 0x0000001C */
};

/**
 * Mediatek camera ltm tuning setting
 * All the member of this structure are confidential
 */
#define LTM_CURVE_SIZE_2 (1728)
#define LTM_CLP_SIZE_2 (108)
struct mtk_img_uapi_regmap_raw_ltm {
    REG_R_LTM_CTRL
        LTM_CTRL;                                               /* 0x00006800 */
    REG_R_LTM_BLK_NUM
        LTM_BLK_NUM;                                            /* 0x00006804 */
    REG_R_LTM_BLK_SZ
        LTM_BLK_SZ;                                             /* 0x00006808 */
    REG_R_LTM_BLK_DIVX
        LTM_BLK_DIVX;                                           /* 0x0000680C */
    REG_R_LTM_BLK_DIVY
        LTM_BLK_DIVY;                                           /* 0x00006810 */
    REG_R_LTM_MAX_DIV
        LTM_MAX_DIV;                                            /* 0x00006814 */
    UINT32
        rsv_8818;                                               /* 0x00006818 */
    REG_R_LTM_CLIP
        LTM_CLIP;                                               /* 0x0000681C */
    REG_R_LTM_TILE_NUM
        LTM_TILE_NUM;                                           /* 0x00006820 */
    REG_R_LTM_TILE_CNTX
        LTM_TILE_CNTX;                                          /* 0x00006824 */
    REG_R_LTM_TILE_CNTY
        LTM_TILE_CNTY;                                          /* 0x00006828 */
    UINT32
        rsv_882C;                                               /* 0x0000682C */
    REG_R_LTM_C_ONLY
        LTM_C_ONLY;                                             /* 0x00006830 */
    REG_R_LTM_CFG
        LTM_CFG;                                                /* 0x00006834 */
    UINT32
        rsv_8838[6];                                  /* 0x00006838..0000684F */
    REG_R_LTM_RESET
        LTM_RESET;                                              /* 0x00006850 */
    REG_R_LTM_INTEN
        LTM_INTEN;                                              /* 0x00006854 */
    REG_R_LTM_INTSTA
        LTM_INTSTA;                                             /* 0x00006858 */
    REG_R_LTM_STATUS
        LTM_STATUS;                                             /* 0x0000685C */
    REG_R_LTM_INPUT_COUNT
        LTM_INPUT_COUNT;                                        /* 0x00006860 */
    REG_R_LTM_OUTPUT_COUNT
        LTM_OUTPUT_COUNT;                                       /* 0x00006864 */
    REG_R_LTM_CHKSUM
        LTM_CHKSUM;                                             /* 0x00006868 */
    REG_R_LTM_TILE_SIZE
        LTM_TILE_SIZE;                                          /* 0x0000686C */
    REG_R_LTM_TILE_EDGE
        LTM_TILE_EDGE;                                          /* 0x00006870 */
    REG_R_LTM_TILE_CROP
        LTM_TILE_CROP;                                          /* 0x00006874 */
    REG_R_LTM_DUMMY_REG
        LTM_DUMMY_REG;                                          /* 0x00006878 */
    REG_R_LTM_SRAM_CFG
        LTM_SRAM_CFG;                                           /* 0x0000687C */
    REG_R_LTM_SRAM_STATUS
        LTM_SRAM_STATUS;                                        /* 0x00006880 */
    UINT32
        rsv_8884[4];                                  /* 0x00006884..00006893 */
    REG_R_LTM_ATPG
        LTM_ATPG;                                               /* 0x00006894 */
    REG_R_LTM_SHADOW_CTRL
        LTM_SHADOW_CTRL;                                        /* 0x00006898 */
    REG_R_LTM_CLIP_TH
        LTM_CLIP_TH;                                            /* 0x0000689C */
    REG_R_LTM_GAIN_MAP
        LTM_GAIN_MAP;                                           /* 0x000068A0 */
    REG_R_LTM_CVNODE_GRP0
        LTM_CVNODE_GRP0;                                        /* 0x000068A4 */
    REG_R_LTM_CVNODE_GRP1
        LTM_CVNODE_GRP1;                                        /* 0x000068A8 */
    REG_R_LTM_CVNODE_GRP2
        LTM_CVNODE_GRP2;                                        /* 0x000068AC */
    REG_R_LTM_CVNODE_GRP3
        LTM_CVNODE_GRP3;                                        /* 0x000068B0 */
    REG_R_LTM_CVNODE_GRP4
        LTM_CVNODE_GRP4;                                        /* 0x000068B4 */
    REG_R_LTM_CVNODE_GRP5
        LTM_CVNODE_GRP5;                                        /* 0x000068B8 */
    REG_R_LTM_CVNODE_GRP6
        LTM_CVNODE_GRP6;                                        /* 0x000068BC */
    REG_R_LTM_CVNODE_GRP7
        LTM_CVNODE_GRP7;                                        /* 0x000068C0 */
    REG_R_LTM_CVNODE_GRP8
        LTM_CVNODE_GRP8;                                        /* 0x000068C4 */
    REG_R_LTM_CVNODE_GRP9
        LTM_CVNODE_GRP9;                                        /* 0x000068C8 */
    REG_R_LTM_CVNODE_GRP10
        LTM_CVNODE_GRP10;                                       /* 0x000068CC */
    REG_R_LTM_CVNODE_GRP11
        LTM_CVNODE_GRP11;                                       /* 0x000068D0 */
    REG_R_LTM_CVNODE_GRP12
        LTM_CVNODE_GRP12;                                       /* 0x000068D4 */
    REG_R_LTM_CVNODE_GRP13
        LTM_CVNODE_GRP13;                                       /* 0x000068D8 */
    REG_R_LTM_CVNODE_GRP14
        LTM_CVNODE_GRP14;                                       /* 0x000068DC */
    REG_R_LTM_CVNODE_GRP15
        LTM_CVNODE_GRP15;                                       /* 0x000068E0 */
    REG_R_LTM_CVNODE_GRP16
        LTM_CVNODE_GRP16;                                       /* 0x000068E4 */
    REG_R_LTM_OUT_STR
        LTM_OUT_STR;                                            /* 0x000068E8 */
    REG_R_LTM_SRAM_PINGPONG
        LTM_SRAM_PINGPONG;                                      /* 0x000068EC */
    REG_R_LTM_AE_DEBUG_B_MSB
        LTM_AE_DEBUG_B_MSB;                                     /* 0x000068F0 */
    REG_R_LTM_AE_DEBUG_B_LSB
        LTM_AE_DEBUG_B_LSB;                                     /* 0x000068F4 */
    REG_R_LTM_AE_DEBUG_GB_MSB
        LTM_AE_DEBUG_GB_MSB;                                    /* 0x000068F8 */
    REG_R_LTM_AE_DEBUG_GB_LSB
        LTM_AE_DEBUG_GB_LSB;                                    /* 0x000068FC */
    REG_R_LTM_AE_DEBUG_GR_MSB
        LTM_AE_DEBUG_GR_MSB;                                    /* 0x00006900 */
    REG_R_LTM_AE_DEBUG_GR_LSB
        LTM_AE_DEBUG_GR_LSB;                                    /* 0x00006904 */
    REG_R_LTM_AE_DEBUG_R_MSB
        LTM_AE_DEBUG_R_MSB;                                     /* 0x00006908 */
    REG_R_LTM_AE_DEBUG_R_LSB
        LTM_AE_DEBUG_R_LSB;                                     /* 0x0000690C */
    REG_R_LTM_ACT_WIN_X
        LTM_ACT_WIN_X;                                          /* 0x00006910 */
    REG_R_LTM_ACT_WIN_Y
        LTM_ACT_WIN_Y;                                          /* 0x00006914 */
    REG_R_LTMTC_CURVE
        LTMTC_CURVE[LTM_CURVE_SIZE_2];                /* 0x00000000..00001AFC */
    REG_R_LTMTC_CLP
        LTMTC_CLP[LTM_CLP_SIZE_2];                    /* 0x00001B00..00001CAC */
};

/**
 * Mediatek camera me tuning setting
 * All the member of this structure are confidential
 */
struct mtk_img_uapi_regmap_raw_me {
    REG_R_ME_TOP
        ME_TOP;                                                 /* 0x00000000 */
    REG_R_ME_FLOW_CTRL
        ME_FLOW_CTRL;                                           /* 0x00000004 */
    REG_R_ME_DCM_CTRL
        ME_DCM_CTRL;                                            /* 0x00000008 */
    REG_R_ME_SA_CTRL
        ME_SA_CTRL;                                             /* 0x0000000C */
    REG_R_ME_DMA_CTRL0
        ME_DMA_CTRL0;                                           /* 0x00000010 */
    REG_R_ME_DMA_CTRL1
        ME_DMA_CTRL1;                                           /* 0x00000014 */
    REG_R_ME_DMA_CTRL2
        ME_DMA_CTRL2;                                           /* 0x00000018 */
    REG_R_ME_CONF_CTRL
        ME_CONF_CTRL;                                           /* 0x0000001C */
    REG_R_ME_PITCH
        ME_PITCH;                                               /* 0x00000020 */
    REG_R_ME_FRAME_SIZE
        ME_FRAME_SIZE;                                          /* 0x00000024 */
    REG_R_ME_BASE_ADDR0
        ME_BASE_ADDR0;                                          /* 0x00000028 */
    REG_R_ME_BASE_ADDR1
        ME_BASE_ADDR1;                                          /* 0x0000002C */
    REG_R_ME_BASE_ADDR2
        ME_BASE_ADDR2;                                          /* 0x00000030 */
    REG_R_ME_BASE_ADDR3
        ME_BASE_ADDR3;                                          /* 0x00000034 */
    REG_R_ME_BASE_ADDR4
        ME_BASE_ADDR4;                                          /* 0x00000038 */
    REG_R_ME_BASE_ADDR5
        ME_BASE_ADDR5;                                          /* 0x0000003C */
    REG_R_ME_BASE_ADDR6
        ME_BASE_ADDR6;                                          /* 0x00000040 */
    REG_R_ME_BASE_ADDR7
        ME_BASE_ADDR7;                                          /* 0x00000044 */
    REG_R_ME_BASE_ADDR8
        ME_BASE_ADDR8;                                          /* 0x00000048 */
    REG_R_ME_BASE_ADDR9
        ME_BASE_ADDR9;                                          /* 0x0000004C */
    REG_R_ME_BASE_ADDR10
        ME_BASE_ADDR10;                                         /* 0x00000050 */
    REG_R_ME_BASE_ADDR11
        ME_BASE_ADDR11;                                         /* 0x00000054 */
    REG_R_ME_BASE_ADDR12
        ME_BASE_ADDR12;                                         /* 0x00000058 */
    REG_R_ME_BASE_ADDR13
        ME_BASE_ADDR13;                                         /* 0x0000005C */
    REG_R_ME_BASE_ADDR14
        ME_BASE_ADDR14;                                         /* 0x00000060 */
    REG_R_ME_BASE_ADDR15
        ME_BASE_ADDR15;                                         /* 0x00000064 */
    REG_R_ME_BASE_ADDR16
        ME_BASE_ADDR16;                                         /* 0x00000068 */
    REG_R_ME_BASE_ADDR17
        ME_BASE_ADDR17;                                         /* 0x0000006C */
    REG_R_ME_BASE_ADDR18
        ME_BASE_ADDR18;                                         /* 0x00000070 */
    REG_R_ME_BASE_ADDR19
        ME_BASE_ADDR19;                                         /* 0x00000074 */
    REG_R_ME_BASE_ADDR20
        ME_BASE_ADDR20;                                         /* 0x00000078 */
    REG_R_ME_BASE_ADDR21
        ME_BASE_ADDR21;                                         /* 0x0000007C */
    REG_R_ME_BASE_ADDR22
        ME_BASE_ADDR22;                                         /* 0x00000080 */
    REG_R_ME_BASE_ADDR23
        ME_BASE_ADDR23;                                         /* 0x00000084 */
    REG_R_ME_BASE_ADDR24
        ME_BASE_ADDR24;                                         /* 0x00000088 */
    REG_R_ME_BASE_ADDR25
        ME_BASE_ADDR25;                                         /* 0x0000008C */
    REG_R_ME_BASE_ADDR26
        ME_BASE_ADDR26;                                         /* 0x00000090 */
    REG_R_ME_BASE_ADDR27
        ME_BASE_ADDR27;                                         /* 0x00000094 */
    REG_R_ME_BASE_ADDR28
        ME_BASE_ADDR28;                                         /* 0x00000098 */
    REG_R_ME_BASE_ADDR29
        ME_BASE_ADDR29;                                         /* 0x0000009C */
    REG_R_ME_BASE_ADDR30
        ME_BASE_ADDR30;                                         /* 0x000000A0 */
    REG_R_ME_BASE_ADDR31
        ME_BASE_ADDR31;                                         /* 0x000000A4 */
    REG_R_ME_BASE_ADDR32
        ME_BASE_ADDR32;                                         /* 0x000000A8 */
    REG_R_ME_BASE_ADDR33
        ME_BASE_ADDR33;                                         /* 0x000000AC */
    REG_R_ME_BASE_ADDR34
        ME_BASE_ADDR34;                                         /* 0x000000B0 */
    REG_R_ME_BASE_ADDR35
        ME_BASE_ADDR35;                                         /* 0x000000B4 */
    REG_R_ME_BASE_ADDR36
        ME_BASE_ADDR36;                                         /* 0x000000B8 */
    REG_R_ME_BASE_ADDR37
        ME_BASE_ADDR37;                                         /* 0x000000BC */
    REG_R_ME_BASE_ADDR38
        ME_BASE_ADDR38;                                         /* 0x000000C0 */
    REG_R_ME_BASE_ADDR39
        ME_BASE_ADDR39;                                         /* 0x000000C4 */
    REG_R_ME_BASE_ADDR40
        ME_BASE_ADDR40;                                         /* 0x000000C8 */
    REG_R_ME_GROUP_OFFSET0
        ME_GROUP_OFFSET0;                                       /* 0x000000CC */
    REG_R_ME_GROUP_OFFSET1
        ME_GROUP_OFFSET1;                                       /* 0x000000D0 */
    REG_R_ME_GROUP_OFFSET2
        ME_GROUP_OFFSET2;                                       /* 0x000000D4 */
    REG_R_ME_TRIG
        ME_TRIG;                                                /* 0x000000D8 */
    REG_R_ME_INTR_EN
        ME_INTR_EN;                                             /* 0x000000DC */
    REG_R_ME_INTR_STA
        ME_INTR_STA;                                            /* 0x000000E0 */
    REG_R_ME_ME_TCY_SLOPE_CTRL1
        ME_ME_TCY_SLOPE_CTRL1;                                  /* 0x000000E4 */
    REG_R_ME_ME_TCY_SLOPE_CTRL2
        ME_ME_TCY_SLOPE_CTRL2;                                  /* 0x000000E8 */
    REG_R_ME_ME_TCY_SLOPE_CTRL3
        ME_ME_TCY_SLOPE_CTRL3;                                  /* 0x000000EC */
    REG_R_ME_ME_TCY_SLOPE_CTRL4
        ME_ME_TCY_SLOPE_CTRL4;                                  /* 0x000000F0 */
    REG_R_ME_FRAME_DRZ_APL
        ME_FRAME_DRZ_APL;                                       /* 0x000000F4 */
    REG_R_ME_HW2_APL_CTRL
        ME_HW2_APL_CTRL;                                        /* 0x000000F8 */
    REG_R_ME_INK_CTRL
        ME_INK_CTRL;                                            /* 0x000000FC */
    REG_R_ME_INK_MASK
        ME_INK_MASK;                                            /* 0x00000100 */
    REG_R_ME_INK_COLOR0
        ME_INK_COLOR0;                                          /* 0x00000104 */
    REG_R_ME_INK_COLOR1
        ME_INK_COLOR1;                                          /* 0x00000108 */
    REG_R_ME_INK_COLOR2
        ME_INK_COLOR2;                                          /* 0x0000010C */
    REG_R_ME_INK_COLOR3
        ME_INK_COLOR3;                                          /* 0x00000110 */
    REG_R_ME_INK_MV_0
        ME_INK_MV_0;                                            /* 0x00000114 */
    REG_R_ME_INK_MV_1
        ME_INK_MV_1;                                            /* 0x00000118 */
    REG_R_ME_ME_FORCE_MV_1
        ME_ME_FORCE_MV_1;                                       /* 0x0000011C */
    REG_R_ME_ME_FORCE_MV_2
        ME_ME_FORCE_MV_2;                                       /* 0x00000120 */
    REG_R_ME_CRC_CTRL
        ME_CRC_CTRL;                                            /* 0x00000124 */
    REG_R_ME_DBG_CTRL
        ME_DBG_CTRL;                                            /* 0x00000128 */
    REG_R_ME_RESERVE0
        ME_RESERVE0;                                            /* 0x0000012C */
    REG_R_ME_RESERVE1
        ME_RESERVE1;                                            /* 0x00000130 */
    REG_R_ME_DFTC
        ME_DFTC;                                                /* 0x00000134 */
    UINT32
        rsv_0138[18];                                 /* 0x00000138..0000017F */
    REG_R_ME_DMA_SEC_CTRL_0
        ME_DMA_SEC_CTRL_0;                                      /* 0x00000180 */
    REG_R_ME_DMA_SEC_CTRL_1
        ME_DMA_SEC_CTRL_1;                                      /* 0x00000184 */
    REG_R_ME_DMA_SEC_CTRL_2
        ME_DMA_SEC_CTRL_2;                                      /* 0x00000188 */
    UINT32
        rsv_018C[29];                                 /* 0x0000018C..000001FF */
    REG_R_ME_ME_LUMA_CMPS_CTRL
        ME_ME_LUMA_CMPS_CTRL;                                   /* 0x00000200 */
    REG_R_ME_ME_CURR_BLK_CTRL_1
        ME_ME_CURR_BLK_CTRL_1;                                  /* 0x00000204 */
    REG_R_ME_ME_CURR_BLK_CTRL_2
        ME_ME_CURR_BLK_CTRL_2;                                  /* 0x00000208 */
    REG_R_ME_ME_CURR_BLK_CANDIDATE_CTRL
        ME_ME_CURR_BLK_CANDIDATE_CTRL;                          /* 0x0000020C */
    REG_R_ME_ME_CURR_BLK_COST_CTRL_1
        ME_ME_CURR_BLK_COST_CTRL_1;                             /* 0x00000210 */
    REG_R_ME_ME_L0_CURR_BLK_COST_CTRL
        ME_ME_L0_CURR_BLK_COST_CTRL;                            /* 0x00000214 */
    REG_R_ME_ME_L0_RAND_HORZ_LUT_1
        ME_ME_L0_RAND_HORZ_LUT_1;                               /* 0x00000218 */
    REG_R_ME_ME_L0_RAND_HORZ_LUT_2
        ME_ME_L0_RAND_HORZ_LUT_2;                               /* 0x0000021C */
    REG_R_ME_ME_L0_RAND_VERT_LUT_1
        ME_ME_L0_RAND_VERT_LUT_1;                               /* 0x00000220 */
    REG_R_ME_ME_L0_RAND_VERT_LUT_2
        ME_ME_L0_RAND_VERT_LUT_2;                               /* 0x00000224 */
    REG_R_ME_ME_L0_VAR_TO_CORNER_LEVEL_CTRL1
        ME_ME_L0_VAR_TO_CORNER_LEVEL_CTRL1;                     /* 0x00000228 */
    REG_R_ME_ME_L0_VAR_TO_CORNER_LEVEL_CTRL2
        ME_ME_L0_VAR_TO_CORNER_LEVEL_CTRL2;                     /* 0x0000022C */
    REG_R_ME_ME_L0_HARRIS_TO_CORNER_LEVEL_CTRL1
        ME_ME_L0_HARRIS_TO_CORNER_LEVEL_CTRL1;                  /* 0x00000230 */
    REG_R_ME_ME_L0_HARRIS_TO_CORNER_LEVEL_CTRL2
        ME_ME_L0_HARRIS_TO_CORNER_LEVEL_CTRL2;                  /* 0x00000234 */
    REG_R_ME_ME_L0_HARRIS_TO_CORNER_LEVEL_CTRL3
        ME_ME_L0_HARRIS_TO_CORNER_LEVEL_CTRL3;                  /* 0x00000238 */
    REG_R_ME_ME_L0_HARRIS_TO_CORNER_LEVEL_CTRL4
        ME_ME_L0_HARRIS_TO_CORNER_LEVEL_CTRL4;                  /* 0x0000023C */
    REG_R_ME_ME_L0_HARRIS_TO_CORNER_LEVEL_CTRL5
        ME_ME_L0_HARRIS_TO_CORNER_LEVEL_CTRL5;                  /* 0x00000240 */
    REG_R_ME_ME_L0_HARRIS_TO_CORNER_LEVEL_CTRL6
        ME_ME_L0_HARRIS_TO_CORNER_LEVEL_CTRL6;                  /* 0x00000244 */
    REG_R_ME_ME_L1_CURR_BLK_COST_CTRL
        ME_ME_L1_CURR_BLK_COST_CTRL;                            /* 0x00000248 */
    REG_R_ME_ME_L1_RAND_HORZ_LUT_1
        ME_ME_L1_RAND_HORZ_LUT_1;                               /* 0x0000024C */
    REG_R_ME_ME_L1_RAND_HORZ_LUT_2
        ME_ME_L1_RAND_HORZ_LUT_2;                               /* 0x00000250 */
    REG_R_ME_ME_L1_RAND_VERT_LUT_1
        ME_ME_L1_RAND_VERT_LUT_1;                               /* 0x00000254 */
    REG_R_ME_ME_L1_RAND_VERT_LUT_2
        ME_ME_L1_RAND_VERT_LUT_2;                               /* 0x00000258 */
    REG_R_ME_ME_L1_VAR_TO_CORNER_LEVEL_CTRL1
        ME_ME_L1_VAR_TO_CORNER_LEVEL_CTRL1;                     /* 0x0000025C */
    REG_R_ME_ME_L1_VAR_TO_CORNER_LEVEL_CTRL2
        ME_ME_L1_VAR_TO_CORNER_LEVEL_CTRL2;                     /* 0x00000260 */
    REG_R_ME_ME_L1_HARRIS_TO_CORNER_LEVEL_CTRL1
        ME_ME_L1_HARRIS_TO_CORNER_LEVEL_CTRL1;                  /* 0x00000264 */
    REG_R_ME_ME_L1_HARRIS_TO_CORNER_LEVEL_CTRL2
        ME_ME_L1_HARRIS_TO_CORNER_LEVEL_CTRL2;                  /* 0x00000268 */
    REG_R_ME_ME_L1_HARRIS_TO_CORNER_LEVEL_CTRL3
        ME_ME_L1_HARRIS_TO_CORNER_LEVEL_CTRL3;                  /* 0x0000026C */
    REG_R_ME_ME_L1_HARRIS_TO_CORNER_LEVEL_CTRL4
        ME_ME_L1_HARRIS_TO_CORNER_LEVEL_CTRL4;                  /* 0x00000270 */
    REG_R_ME_ME_L1_HARRIS_TO_CORNER_LEVEL_CTRL5
        ME_ME_L1_HARRIS_TO_CORNER_LEVEL_CTRL5;                  /* 0x00000274 */
    REG_R_ME_ME_L1_HARRIS_TO_CORNER_LEVEL_CTRL6
        ME_ME_L1_HARRIS_TO_CORNER_LEVEL_CTRL6;                  /* 0x00000278 */
    REG_R_ME_ME_FRM_STAT_CTRL
        ME_ME_FRM_STAT_CTRL;                                    /* 0x0000027C */
    REG_R_ME_ME_SEARCH_RANGE
        ME_ME_SEARCH_RANGE;                                     /* 0x00000280 */
    REG_R_ME_MVP_SEARCH_RANGE
        ME_MVP_SEARCH_RANGE;                                    /* 0x00000284 */
    REG_R_ME_ME_L0_HISTOGRAM_MV_1
        ME_ME_L0_HISTOGRAM_MV_1;                                /* 0x00000288 */
    REG_R_ME_ME_L0_HISTOGRAM_MV_2
        ME_ME_L0_HISTOGRAM_MV_2;                                /* 0x0000028C */
    REG_R_ME_ME_L0_HISTOGRAM_MV_3
        ME_ME_L0_HISTOGRAM_MV_3;                                /* 0x00000290 */
    REG_R_ME_ME_L0_HISTOGRAM_MV_4
        ME_ME_L0_HISTOGRAM_MV_4;                                /* 0x00000294 */
    REG_R_ME_ME_L1_HISTOGRAM_MV_1
        ME_ME_L1_HISTOGRAM_MV_1;                                /* 0x00000298 */
    REG_R_ME_ME_L1_HISTOGRAM_MV_2
        ME_ME_L1_HISTOGRAM_MV_2;                                /* 0x0000029C */
    REG_R_ME_ME_L1_HISTOGRAM_MV_3
        ME_ME_L1_HISTOGRAM_MV_3;                                /* 0x000002A0 */
    REG_R_ME_ME_L1_HISTOGRAM_MV_4
        ME_ME_L1_HISTOGRAM_MV_4;                                /* 0x000002A4 */
    REG_R_ME_CONF_HARRIS_1
        ME_CONF_HARRIS_1;                                       /* 0x000002A8 */
    REG_R_ME_CONF_HARRIS_2
        ME_CONF_HARRIS_2;                                       /* 0x000002AC */
    REG_R_ME_CONF_HARRIS_3
        ME_CONF_HARRIS_3;                                       /* 0x000002B0 */
    REG_R_ME_CONF_MV_BLK_EDGE_1
        ME_CONF_MV_BLK_EDGE_1;                                  /* 0x000002B4 */
    REG_R_ME_CONF_MV_BLK_EDGE_2
        ME_CONF_MV_BLK_EDGE_2;                                  /* 0x000002B8 */
    REG_R_ME_CONF_MV_BLK_EDGE_3
        ME_CONF_MV_BLK_EDGE_3;                                  /* 0x000002BC */
    REG_R_ME_CONF_MV_FIL
        ME_CONF_MV_FIL;                                         /* 0x000002C0 */
    REG_R_ME_CONF_PARAM1
        ME_CONF_PARAM1;                                         /* 0x000002C4 */
    REG_R_ME_CONF_PARAM2
        ME_CONF_PARAM2;                                         /* 0x000002C8 */
    REG_R_ME_MV_FIL
        ME_MV_FIL;                                              /* 0x000002CC */
    REG_R_ME_MV_BLD_SLF_WT_0
        ME_MV_BLD_SLF_WT_0;                                     /* 0x000002D0 */
    REG_R_ME_MV_BLD_SLF_WT_1
        ME_MV_BLD_SLF_WT_1;                                     /* 0x000002D4 */
    REG_R_ME_MV_BLD_SLF_WT_2
        ME_MV_BLD_SLF_WT_2;                                     /* 0x000002D8 */
    REG_R_ME_MV2MAP_HORI_STEP
        ME_MV2MAP_HORI_STEP;                                    /* 0x000002DC */
    REG_R_ME_MV2MAP_VERT_STEP
        ME_MV2MAP_VERT_STEP;                                    /* 0x000002E0 */
    REG_R_ME_MV2MAP_HORI_INT_OFST
        ME_MV2MAP_HORI_INT_OFST;                                /* 0x000002E4 */
    REG_R_ME_MV2MAP_HORI_SUB_OFST
        ME_MV2MAP_HORI_SUB_OFST;                                /* 0x000002E8 */
    REG_R_ME_MV2MAP_VERT_INT_OFST
        ME_MV2MAP_VERT_INT_OFST;                                /* 0x000002EC */
    REG_R_ME_MV2MAP_VERT_SUB_OFST
        ME_MV2MAP_VERT_SUB_OFST;                                /* 0x000002F0 */
    UINT32
        rsv_02F4[3];                                  /* 0x000002F4..000002FF */
    REG_R_ME_CONF_MV
        ME_CONF_MV;                                             /* 0x00000300 */
    REG_R_ME_CONF_SAD
        ME_CONF_SAD;                                            /* 0x00000304 */
    REG_R_ME_CONF_SLK_SAD_1
        ME_CONF_SLK_SAD_1;                                      /* 0x00000308 */
    REG_R_ME_CONF_SLK_SAD_2
        ME_CONF_SLK_SAD_2;                                      /* 0x0000030C */
    REG_R_ME_CONF_SLK_SAD_3
        ME_CONF_SLK_SAD_3;                                      /* 0x00000310 */
    REG_R_ME_CONF_FRM_STAT1
        ME_CONF_FRM_STAT1;                                      /* 0x00000314 */
    REG_R_ME_CONF_FRM_STAT2
        ME_CONF_FRM_STAT2;                                      /* 0x00000318 */
    REG_R_ME_ME_CURR_BLK_CTRL_3
        ME_ME_CURR_BLK_CTRL_3;                                  /* 0x0000031C */
    REG_R_ME_ME_CURR_BLK_CTRL_4
        ME_ME_CURR_BLK_CTRL_4;                                  /* 0x00000320 */
    REG_R_ME_ME_CURR_BLK_COST_CTRL_2
        ME_ME_CURR_BLK_COST_CTRL_2;                             /* 0x00000324 */
    REG_R_ME_ME_L0_CURR_BLK_CTRL_1
        ME_ME_L0_CURR_BLK_CTRL_1;                               /* 0x00000328 */
    REG_R_ME_ME_L0_CURR_BLK_CTRL_2
        ME_ME_L0_CURR_BLK_CTRL_2;                               /* 0x0000032C */
    REG_R_ME_ME_L0_RAND_PNLTY_CTRL
        ME_ME_L0_RAND_PNLTY_CTRL;                               /* 0x00000330 */
    REG_R_ME_ME_L0_AVG_PNLTY_CTRL_1
        ME_ME_L0_AVG_PNLTY_CTRL_1;                              /* 0x00000334 */
    REG_R_ME_ME_L0_TMPR_PNLTY_CTRL_1
        ME_ME_L0_TMPR_PNLTY_CTRL_1;                             /* 0x00000338 */
    REG_R_ME_ME_L0_HIER_PNLTY_CTRL
        ME_ME_L0_HIER_PNLTY_CTRL;                               /* 0x0000033C */
    REG_R_ME_ME_L0_MV_PNLTY_CTRL
        ME_ME_L0_MV_PNLTY_CTRL;                                 /* 0x00000340 */
    REG_R_ME_ME_L0_STILL_STRIP_CTRL_1
        ME_ME_L0_STILL_STRIP_CTRL_1;                            /* 0x00000344 */
    REG_R_ME_ME_L0_STILL_STRIP_CTRL_2
        ME_ME_L0_STILL_STRIP_CTRL_2;                            /* 0x00000348 */
    REG_R_ME_ME_L0_STILL_STRIP_CTRL_3
        ME_ME_L0_STILL_STRIP_CTRL_3;                            /* 0x0000034C */
    REG_R_ME_ME_L0_DENOISE_CTRL1
        ME_ME_L0_DENOISE_CTRL1;                                 /* 0x00000350 */
    REG_R_ME_ME_L0_DENOISE_CTRL2
        ME_ME_L0_DENOISE_CTRL2;                                 /* 0x00000354 */
    REG_R_ME_ME_L0_DENOISE_CTRL3
        ME_ME_L0_DENOISE_CTRL3;                                 /* 0x00000358 */
    REG_R_ME_ME_L0_DENOISE_CTRL4
        ME_ME_L0_DENOISE_CTRL4;                                 /* 0x0000035C */
    REG_R_ME_ME_L0_DENOISE_CTRL5
        ME_ME_L0_DENOISE_CTRL5;                                 /* 0x00000360 */
    REG_R_ME_ME_L0_DENOISE_CTRL6
        ME_ME_L0_DENOISE_CTRL6;                                 /* 0x00000364 */
    REG_R_ME_ME_L0_DENOISE_CTRL7
        ME_ME_L0_DENOISE_CTRL7;                                 /* 0x00000368 */
    REG_R_ME_ME_L0_DENOISE_CTRL8
        ME_ME_L0_DENOISE_CTRL8;                                 /* 0x0000036C */
    REG_R_ME_ME_L0_PREPARE_MV_CTRL
        ME_ME_L0_PREPARE_MV_CTRL;                               /* 0x00000370 */
    REG_R_ME_ME_L1_CURR_BLK_CTRL_1
        ME_ME_L1_CURR_BLK_CTRL_1;                               /* 0x00000374 */
    REG_R_ME_ME_L1_CURR_BLK_CTRL_2
        ME_ME_L1_CURR_BLK_CTRL_2;                               /* 0x00000378 */
    REG_R_ME_ME_L1_RAND_PNLTY_CTRL
        ME_ME_L1_RAND_PNLTY_CTRL;                               /* 0x0000037C */
    REG_R_ME_ME_L1_AVG_PNLTY_CTRL_1
        ME_ME_L1_AVG_PNLTY_CTRL_1;                              /* 0x00000380 */
    REG_R_ME_ME_L1_TMPR_PNLTY_CTRL_1
        ME_ME_L1_TMPR_PNLTY_CTRL_1;                             /* 0x00000384 */
    REG_R_ME_ME_L1_MV_PNLTY_CTRL
        ME_ME_L1_MV_PNLTY_CTRL;                                 /* 0x00000388 */
    REG_R_ME_ME_L1_STILL_STRIP_CTRL_1
        ME_ME_L1_STILL_STRIP_CTRL_1;                            /* 0x0000038C */
    REG_R_ME_ME_L1_STILL_STRIP_CTRL_2
        ME_ME_L1_STILL_STRIP_CTRL_2;                            /* 0x00000390 */
    REG_R_ME_ME_L1_STILL_STRIP_CTRL_3
        ME_ME_L1_STILL_STRIP_CTRL_3;                            /* 0x00000394 */
    REG_R_ME_ME_L1_DENOISE_CTRL1
        ME_ME_L1_DENOISE_CTRL1;                                 /* 0x00000398 */
    REG_R_ME_ME_L1_DENOISE_CTRL2
        ME_ME_L1_DENOISE_CTRL2;                                 /* 0x0000039C */
    REG_R_ME_ME_L1_DENOISE_CTRL3
        ME_ME_L1_DENOISE_CTRL3;                                 /* 0x000003A0 */
    REG_R_ME_ME_L1_DENOISE_CTRL4
        ME_ME_L1_DENOISE_CTRL4;                                 /* 0x000003A4 */
    REG_R_ME_ME_L1_DENOISE_CTRL5
        ME_ME_L1_DENOISE_CTRL5;                                 /* 0x000003A8 */
    REG_R_ME_ME_L1_DENOISE_CTRL6
        ME_ME_L1_DENOISE_CTRL6;                                 /* 0x000003AC */
    REG_R_ME_ME_L1_DENOISE_CTRL7
        ME_ME_L1_DENOISE_CTRL7;                                 /* 0x000003B0 */
    REG_R_ME_ME_L1_DENOISE_CTRL8
        ME_ME_L1_DENOISE_CTRL8;                                 /* 0x000003B4 */
    REG_R_ME_ME_L1_PREPARE_MV_CTRL
        ME_ME_L1_PREPARE_MV_CTRL;                               /* 0x000003B8 */
    REG_R_ME_ME_FMB_PARAM0
        ME_ME_FMB_PARAM0;                                       /* 0x000003BC */
    REG_R_ME_ME_FMB_PARAM1
        ME_ME_FMB_PARAM1;                                       /* 0x000003C0 */
    REG_R_ME_ME_MMG_MVCLUSTER_PARAM0
        ME_ME_MMG_MVCLUSTER_PARAM0;                             /* 0x000003C4 */
    REG_R_ME_ME_MMG_MVCLUSTER_PARAM1
        ME_ME_MMG_MVCLUSTER_PARAM1;                             /* 0x000003C8 */
    REG_R_ME_ME_MMG_PARAM0
        ME_ME_MMG_PARAM0;                                       /* 0x000003CC */
    REG_R_ME_ME_MMG_PARAM1
        ME_ME_MMG_PARAM1;                                       /* 0x000003D0 */
    REG_R_ME_ME_MMG_PARAM2
        ME_ME_MMG_PARAM2;                                       /* 0x000003D4 */
    REG_R_ME_ME_MMG_PARAM3
        ME_ME_MMG_PARAM3;                                       /* 0x000003D8 */
    REG_R_ME_ME_GMM_PARAM0
        ME_ME_GMM_PARAM0;                                       /* 0x000003DC */
    REG_R_ME_ME_GMM_PARAM1
        ME_ME_GMM_PARAM1;                                       /* 0x000003E0 */
    REG_R_ME_ME_GMM_PARAM2
        ME_ME_GMM_PARAM2;                                       /* 0x000003E4 */
    REG_R_ME_ME_MMG_LCNF_PARAM0
        ME_ME_MMG_LCNF_PARAM0;                                  /* 0x000003E8 */
    REG_R_ME_ME_MMG_LCNF_PARAM1
        ME_ME_MMG_LCNF_PARAM1;                                  /* 0x000003EC */
    REG_R_ME_ME_MMG_LCNF_PARAM2
        ME_ME_MMG_LCNF_PARAM2;                                  /* 0x000003F0 */
    REG_R_ME_ME_MMG_LCNF_PARAM3
        ME_ME_MMG_LCNF_PARAM3;                                  /* 0x000003F4 */
    REG_R_ME_ME_MMG_LCNF_PARAM4
        ME_ME_MMG_LCNF_PARAM4;                                  /* 0x000003F8 */
    REG_R_ME_ME_MMG_LCNF_PARAM5
        ME_ME_MMG_LCNF_PARAM5;                                  /* 0x000003FC */
    REG_R_ME_ME_MMG_LCNF_PARAM6
        ME_ME_MMG_LCNF_PARAM6;                                  /* 0x00000400 */
    REG_R_ME_ME_MMG_LCNF_PARAM7
        ME_ME_MMG_LCNF_PARAM7;                                  /* 0x00000404 */
    REG_R_ME_ME_MMG_MODEL0
        ME_ME_MMG_MODEL0;                                       /* 0x00000408 */
    REG_R_ME_ME_MMG_MODEL1
        ME_ME_MMG_MODEL1;                                       /* 0x0000040C */
    REG_R_ME_ME_MMG_MODEL2
        ME_ME_MMG_MODEL2;                                       /* 0x00000410 */
    REG_R_ME_ME_MMG_MODEL3
        ME_ME_MMG_MODEL3;                                       /* 0x00000414 */
    REG_R_ME_ME_MMG_MODEL4
        ME_ME_MMG_MODEL4;                                       /* 0x00000418 */
    REG_R_ME_ME_MMG_MODEL5
        ME_ME_MMG_MODEL5;                                       /* 0x0000041C */
    REG_R_ME_ME_MMG_MODEL6
        ME_ME_MMG_MODEL6;                                       /* 0x00000420 */
    REG_R_ME_ME_MMG_MODEL7
        ME_ME_MMG_MODEL7;                                       /* 0x00000424 */
    REG_R_ME_ME_MMG_RST0
        ME_ME_MMG_RST0;                                         /* 0x00000428 */
    REG_R_ME_ME_MMG_RST1
        ME_ME_MMG_RST1;                                         /* 0x0000042C */
    REG_R_ME_ME_MMG_LCNF_PARAM8
        ME_ME_MMG_LCNF_PARAM8;                                  /* 0x00000430 */
    REG_R_ME_ME_MMG_LCNF_PARAM9
        ME_ME_MMG_LCNF_PARAM9;                                  /* 0x00000434 */
    REG_R_ME_ME_MMG_LCNF_PARAM10
        ME_ME_MMG_LCNF_PARAM10;                                 /* 0x00000438 */
    REG_R_ME_ME_MMG_LCNF_PARAM11
        ME_ME_MMG_LCNF_PARAM11;                                 /* 0x0000043C */
    REG_R_ME_ME_MMG_LCNF_PARAM12
        ME_ME_MMG_LCNF_PARAM12;                                 /* 0x00000440 */
    REG_R_ME_ME_MMG_LCNF_PARAM13
        ME_ME_MMG_LCNF_PARAM13;                                 /* 0x00000444 */
    REG_R_ME_ME_MMG_RGN00
        ME_ME_MMG_RGN00;                                        /* 0x00000448 */
    REG_R_ME_ME_MMG_RGN04
        ME_ME_MMG_RGN04;                                        /* 0x0000044C */
    REG_R_ME_ME_MMG_RGN08
        ME_ME_MMG_RGN08;                                        /* 0x00000450 */
    REG_R_ME_ME_MMG_RGN0C
        ME_ME_MMG_RGN0C;                                        /* 0x00000454 */
    REG_R_ME_ME_MMG_RGN10
        ME_ME_MMG_RGN10;                                        /* 0x00000458 */
    REG_R_ME_ME_MMG_RGN14
        ME_ME_MMG_RGN14;                                        /* 0x0000045C */
    REG_R_ME_ME_MMG_RGN18
        ME_ME_MMG_RGN18;                                        /* 0x00000460 */
    REG_R_ME_ME_MMG_RGN1C
        ME_ME_MMG_RGN1C;                                        /* 0x00000464 */
    REG_R_ME_ME_MMG_RGN20
        ME_ME_MMG_RGN20;                                        /* 0x00000468 */
    REG_R_ME_ME_MMG_RGN24
        ME_ME_MMG_RGN24;                                        /* 0x0000046C */
    REG_R_ME_ME_MMG_RGN28
        ME_ME_MMG_RGN28;                                        /* 0x00000470 */
    REG_R_ME_ME_MMG_RGN2C
        ME_ME_MMG_RGN2C;                                        /* 0x00000474 */
    REG_R_ME_ME_MMG_RGN30
        ME_ME_MMG_RGN30;                                        /* 0x00000478 */
    REG_R_ME_ME_MMG_RGN34
        ME_ME_MMG_RGN34;                                        /* 0x0000047C */
    REG_R_ME_ME_MMG_RGN38
        ME_ME_MMG_RGN38;                                        /* 0x00000480 */
    REG_R_ME_ME_MMG_RGN3C
        ME_ME_MMG_RGN3C;                                        /* 0x00000484 */
    REG_R_ME_ME_MMG_RGN40
        ME_ME_MMG_RGN40;                                        /* 0x00000488 */
    REG_R_ME_ME_MMG_RGN44
        ME_ME_MMG_RGN44;                                        /* 0x0000048C */
    REG_R_ME_ME_MMG_RGN48
        ME_ME_MMG_RGN48;                                        /* 0x00000490 */
    REG_R_ME_ME_MMG_RGN4C
        ME_ME_MMG_RGN4C;                                        /* 0x00000494 */
    REG_R_ME_ME_MMG_RGN50
        ME_ME_MMG_RGN50;                                        /* 0x00000498 */
    REG_R_ME_ME_MMG_RGN54
        ME_ME_MMG_RGN54;                                        /* 0x0000049C */
    REG_R_ME_ME_MMG_RGN58
        ME_ME_MMG_RGN58;                                        /* 0x000004A0 */
    REG_R_ME_ME_MMG_RGN5C
        ME_ME_MMG_RGN5C;                                        /* 0x000004A4 */
    REG_R_ME_ME_HISTOGRAM_MV_1
        ME_ME_HISTOGRAM_MV_1;                                   /* 0x000004A8 */
    REG_R_ME_ME_HISTOGRAM_MV_2
        ME_ME_HISTOGRAM_MV_2;                                   /* 0x000004AC */
    REG_R_ME_ME_HISTOGRAM_MV_3
        ME_ME_HISTOGRAM_MV_3;                                   /* 0x000004B0 */
    REG_R_ME_ME_HISTOGRAM_MV_4
        ME_ME_HISTOGRAM_MV_4;                                   /* 0x000004B4 */
    REG_R_ME_ME_HISTOGRAM_MV_5
        ME_ME_HISTOGRAM_MV_5;                                   /* 0x000004B8 */
    REG_R_ME_ME_HISTOGRAM_MV_6
        ME_ME_HISTOGRAM_MV_6;                                   /* 0x000004BC */
    REG_R_ME_SLK_CEN
        ME_SLK_CEN;                                             /* 0x000004C0 */
    REG_R_ME_SLK_RR_CON0
        ME_SLK_RR_CON0;                                         /* 0x000004C4 */
    REG_R_ME_SLK_RR_CON1
        ME_SLK_RR_CON1;                                         /* 0x000004C8 */
    REG_R_ME_SLK_GAIN
        ME_SLK_GAIN;                                            /* 0x000004CC */
    REG_R_ME_SLK_HRZ
        ME_SLK_HRZ;                                             /* 0x000004D0 */
    REG_R_ME_SLK_VRZ
        ME_SLK_VRZ;                                             /* 0x000004D4 */
    REG_R_ME_SLK_SLP_CON0
        ME_SLK_SLP_CON0;                                        /* 0x000004D8 */
    REG_R_ME_SLK_SLP_CON1
        ME_SLK_SLP_CON1;                                        /* 0x000004DC */
    REG_R_ME_SLK_SLP_CON2
        ME_SLK_SLP_CON2;                                        /* 0x000004E0 */
    REG_R_ME_SLK_SLP_CON3
        ME_SLK_SLP_CON3;                                        /* 0x000004E4 */
    UINT32
        rsv_04E8[70];                                 /* 0x000004E8..000005FF */
    REG_R_ME_HW1_APL_STA
        ME_HW1_APL_STA;                                         /* 0x00000600 */
    REG_R_ME_ME_MMG_MVCLUSTER0
        ME_ME_MMG_MVCLUSTER0;                                   /* 0x00000604 */
    REG_R_ME_ME_MMG_MVCLUSTER1
        ME_ME_MMG_MVCLUSTER1;                                   /* 0x00000608 */
    REG_R_ME_ME_MMG_MVCLUSTER2
        ME_ME_MMG_MVCLUSTER2;                                   /* 0x0000060C */
    REG_R_ME_ME_MMG_MVCLUSTER3
        ME_ME_MMG_MVCLUSTER3;                                   /* 0x00000610 */
    REG_R_ME_ME_MMG_MVCLUSTER4
        ME_ME_MMG_MVCLUSTER4;                                   /* 0x00000614 */
    REG_R_ME_ME_MMG_MVCLUSTER5
        ME_ME_MMG_MVCLUSTER5;                                   /* 0x00000618 */
    REG_R_ME_ME_MMG_MVCLUSTER6
        ME_ME_MMG_MVCLUSTER6;                                   /* 0x0000061C */
    REG_R_ME_ME_MMG_MVCLUSTER7
        ME_ME_MMG_MVCLUSTER7;                                   /* 0x00000620 */
    REG_R_ME_ME_MMG_MVCLUSTER_CNT0
        ME_ME_MMG_MVCLUSTER_CNT0;                               /* 0x00000624 */
    REG_R_ME_ME_MMG_MVCLUSTER_CNT2
        ME_ME_MMG_MVCLUSTER_CNT2;                               /* 0x00000628 */
    REG_R_ME_ME_MMG_MVCLUSTER_CNT4
        ME_ME_MMG_MVCLUSTER_CNT4;                               /* 0x0000062C */
    REG_R_ME_ME_MMG_MVCLUSTER_CNT6
        ME_ME_MMG_MVCLUSTER_CNT6;                               /* 0x00000630 */
    REG_R_ME_ME_FRM_STAT1
        ME_ME_FRM_STAT1;                                        /* 0x00000634 */
    REG_R_ME_ME_FRM_STAT2
        ME_ME_FRM_STAT2;                                        /* 0x00000638 */
    REG_R_ME_ME_FRM_STAT3
        ME_ME_FRM_STAT3;                                        /* 0x0000063C */
    REG_R_ME_ME_FRM_STAT4
        ME_ME_FRM_STAT4;                                        /* 0x00000640 */
    REG_R_ME_ME_FRM_STAT5
        ME_ME_FRM_STAT5;                                        /* 0x00000644 */
    REG_R_ME_ME_FRM_STAT6
        ME_ME_FRM_STAT6;                                        /* 0x00000648 */
    REG_R_ME_ME_FRM_STAT7
        ME_ME_FRM_STAT7;                                        /* 0x0000064C */
    REG_R_ME_ME_FRM_STAT8
        ME_ME_FRM_STAT8;                                        /* 0x00000650 */
    REG_R_ME_ME_FRM_STAT9
        ME_ME_FRM_STAT9;                                        /* 0x00000654 */
    REG_R_ME_ME_FRM_STAT10
        ME_ME_FRM_STAT10;                                       /* 0x00000658 */
    REG_R_ME_ME_FRM_STAT11
        ME_ME_FRM_STAT11;                                       /* 0x0000065C */
    REG_R_ME_ME_FRM_STAT12
        ME_ME_FRM_STAT12;                                       /* 0x00000660 */
    REG_R_ME_ME_FRM_STAT13
        ME_ME_FRM_STAT13;                                       /* 0x00000664 */
    REG_R_ME_ME_FRM_STAT14
        ME_ME_FRM_STAT14;                                       /* 0x00000668 */
    REG_R_ME_ME_FRM_STAT15
        ME_ME_FRM_STAT15;                                       /* 0x0000066C */
    REG_R_ME_ME_FRM_STAT16
        ME_ME_FRM_STAT16;                                       /* 0x00000670 */
    REG_R_ME_ME_FRM_STAT17
        ME_ME_FRM_STAT17;                                       /* 0x00000674 */
    REG_R_ME_ME_FRM_STAT18
        ME_ME_FRM_STAT18;                                       /* 0x00000678 */
    REG_R_ME_ME_FRM_STAT19
        ME_ME_FRM_STAT19;                                       /* 0x0000067C */
    REG_R_ME_ME_FRM_STAT20
        ME_ME_FRM_STAT20;                                       /* 0x00000680 */
    REG_R_ME_ME_FRM_STAT21
        ME_ME_FRM_STAT21;                                       /* 0x00000684 */
    REG_R_ME_ME_FRM_STAT22
        ME_ME_FRM_STAT22;                                       /* 0x00000688 */
    REG_R_ME_ME_FRM_STAT23
        ME_ME_FRM_STAT23;                                       /* 0x0000068C */
    REG_R_ME_ME_FRM_STAT24
        ME_ME_FRM_STAT24;                                       /* 0x00000690 */
    REG_R_ME_ME_FRM_STAT25
        ME_ME_FRM_STAT25;                                       /* 0x00000694 */
    REG_R_ME_ME_FRM_STAT26
        ME_ME_FRM_STAT26;                                       /* 0x00000698 */
    REG_R_ME_ME_FRM_STAT27
        ME_ME_FRM_STAT27;                                       /* 0x0000069C */
    REG_R_ME_ME_FRM_STAT28
        ME_ME_FRM_STAT28;                                       /* 0x000006A0 */
    REG_R_ME_ME_FRM_STAT29
        ME_ME_FRM_STAT29;                                       /* 0x000006A4 */
    REG_R_ME_ME_FRM_STAT30
        ME_ME_FRM_STAT30;                                       /* 0x000006A8 */
    REG_R_ME_ME_FRM_STAT31
        ME_ME_FRM_STAT31;                                       /* 0x000006AC */
    REG_R_ME_ME_FRM_STAT32
        ME_ME_FRM_STAT32;                                       /* 0x000006B0 */
    REG_R_ME_ME_FRM_STAT33
        ME_ME_FRM_STAT33;                                       /* 0x000006B4 */
    REG_R_ME_ME_FRM_STAT34
        ME_ME_FRM_STAT34;                                       /* 0x000006B8 */
    REG_R_ME_ME_FRM_STAT35
        ME_ME_FRM_STAT35;                                       /* 0x000006BC */
    REG_R_ME_ME_FRM_STAT36
        ME_ME_FRM_STAT36;                                       /* 0x000006C0 */
    REG_R_ME_ME_FRM_STAT37
        ME_ME_FRM_STAT37;                                       /* 0x000006C4 */
    REG_R_ME_ME_FRM_STAT38
        ME_ME_FRM_STAT38;                                       /* 0x000006C8 */
    REG_R_ME_ME_FRM_STAT39
        ME_ME_FRM_STAT39;                                       /* 0x000006CC */
    REG_R_ME_ME_FRM_STAT40
        ME_ME_FRM_STAT40;                                       /* 0x000006D0 */
    REG_R_ME_ME_FRM_STAT41
        ME_ME_FRM_STAT41;                                       /* 0x000006D4 */
    REG_R_ME_ME_FRM_STAT42
        ME_ME_FRM_STAT42;                                       /* 0x000006D8 */
    REG_R_ME_ME_FRM_STAT43
        ME_ME_FRM_STAT43;                                       /* 0x000006DC */
    REG_R_ME_ME_FRM_STAT44
        ME_ME_FRM_STAT44;                                       /* 0x000006E0 */
    REG_R_ME_ME_FRM_STAT45
        ME_ME_FRM_STAT45;                                       /* 0x000006E4 */
    REG_R_ME_ME_FRM_STAT46
        ME_ME_FRM_STAT46;                                       /* 0x000006E8 */
    REG_R_ME_ME_FRM_STAT47
        ME_ME_FRM_STAT47;                                       /* 0x000006EC */
    REG_R_ME_ME_FRM_STAT48
        ME_ME_FRM_STAT48;                                       /* 0x000006F0 */
    REG_R_ME_ME_FRM_STAT49
        ME_ME_FRM_STAT49;                                       /* 0x000006F4 */
    REG_R_ME_ME_FRM_STAT50
        ME_ME_FRM_STAT50;                                       /* 0x000006F8 */
    REG_R_ME_ME_FRM_STAT51
        ME_ME_FRM_STAT51;                                       /* 0x000006FC */
    REG_R_ME_CONF_FRM_STAT3
        ME_CONF_FRM_STAT3;                                      /* 0x00000700 */
    REG_R_ME_CONF_FRM_STAT4
        ME_CONF_FRM_STAT4;                                      /* 0x00000704 */
    REG_R_ME_CONF_FRM_STAT5
        ME_CONF_FRM_STAT5;                                      /* 0x00000708 */
    REG_R_ME_CONF_FRM_STAT6
        ME_CONF_FRM_STAT6;                                      /* 0x0000070C */
    REG_R_ME_CONF_FRM_STAT7
        ME_CONF_FRM_STAT7;                                      /* 0x00000710 */
    REG_R_ME_CONF_FRM_STAT8
        ME_CONF_FRM_STAT8;                                      /* 0x00000714 */
    REG_R_ME_CONF_FRM_STAT9
        ME_CONF_FRM_STAT9;                                      /* 0x00000718 */
    REG_R_ME_CONF_FRM_STAT10
        ME_CONF_FRM_STAT10;                                     /* 0x0000071C */
    REG_R_ME_CONF_FRM_STAT11
        ME_CONF_FRM_STAT11;                                     /* 0x00000720 */
    REG_R_ME_CONF_FRM_STAT12
        ME_CONF_FRM_STAT12;                                     /* 0x00000724 */
    REG_R_ME_CONF_FRM_STAT13
        ME_CONF_FRM_STAT13;                                     /* 0x00000728 */
    REG_R_ME_CONF_FRM_STAT14
        ME_CONF_FRM_STAT14;                                     /* 0x0000072C */
    REG_R_ME_MV_VAL_HIST_X0
        ME_MV_VAL_HIST_X0;                                      /* 0x00000730 */
    REG_R_ME_MV_VAL_HIST_X1
        ME_MV_VAL_HIST_X1;                                      /* 0x00000734 */
    REG_R_ME_MV_VAL_HIST_X2
        ME_MV_VAL_HIST_X2;                                      /* 0x00000738 */
    REG_R_ME_MV_VAL_HIST_X3
        ME_MV_VAL_HIST_X3;                                      /* 0x0000073C */
    REG_R_ME_MV_VAL_HIST_X4
        ME_MV_VAL_HIST_X4;                                      /* 0x00000740 */
    REG_R_ME_MV_VAL_HIST_X5
        ME_MV_VAL_HIST_X5;                                      /* 0x00000744 */
    REG_R_ME_MV_VAL_HIST_X6
        ME_MV_VAL_HIST_X6;                                      /* 0x00000748 */
    REG_R_ME_MV_VAL_HIST_X7
        ME_MV_VAL_HIST_X7;                                      /* 0x0000074C */
    REG_R_ME_MV_VAL_HIST_X8
        ME_MV_VAL_HIST_X8;                                      /* 0x00000750 */
    REG_R_ME_MV_VAL_HIST_X9
        ME_MV_VAL_HIST_X9;                                      /* 0x00000754 */
    REG_R_ME_MV_VAL_HIST_X10
        ME_MV_VAL_HIST_X10;                                     /* 0x00000758 */
    REG_R_ME_MV_VAL_HIST_X11
        ME_MV_VAL_HIST_X11;                                     /* 0x0000075C */
    REG_R_ME_MV_VAL_HIST_Y0
        ME_MV_VAL_HIST_Y0;                                      /* 0x00000760 */
    REG_R_ME_MV_VAL_HIST_Y1
        ME_MV_VAL_HIST_Y1;                                      /* 0x00000764 */
    REG_R_ME_MV_VAL_HIST_Y2
        ME_MV_VAL_HIST_Y2;                                      /* 0x00000768 */
    REG_R_ME_MV_VAL_HIST_Y3
        ME_MV_VAL_HIST_Y3;                                      /* 0x0000076C */
    REG_R_ME_MV_VAL_HIST_Y4
        ME_MV_VAL_HIST_Y4;                                      /* 0x00000770 */
    REG_R_ME_MV_VAL_HIST_Y5
        ME_MV_VAL_HIST_Y5;                                      /* 0x00000774 */
    REG_R_ME_MV_VAL_HIST_Y6
        ME_MV_VAL_HIST_Y6;                                      /* 0x00000778 */
    REG_R_ME_MV_VAL_HIST_Y7
        ME_MV_VAL_HIST_Y7;                                      /* 0x0000077C */
    REG_R_ME_MV_EDGE_HIST_X0
        ME_MV_EDGE_HIST_X0;                                     /* 0x00000780 */
    REG_R_ME_MV_EDGE_HIST_X1
        ME_MV_EDGE_HIST_X1;                                     /* 0x00000784 */
    REG_R_ME_MV_EDGE_HIST_X2
        ME_MV_EDGE_HIST_X2;                                     /* 0x00000788 */
    REG_R_ME_MV_EDGE_HIST_X3
        ME_MV_EDGE_HIST_X3;                                     /* 0x0000078C */
    REG_R_ME_MV_EDGE_HIST_X4
        ME_MV_EDGE_HIST_X4;                                     /* 0x00000790 */
    REG_R_ME_MV_EDGE_HIST_X5
        ME_MV_EDGE_HIST_X5;                                     /* 0x00000794 */
    REG_R_ME_MV_EDGE_HIST_X6
        ME_MV_EDGE_HIST_X6;                                     /* 0x00000798 */
    REG_R_ME_MV_EDGE_HIST_X7
        ME_MV_EDGE_HIST_X7;                                     /* 0x0000079C */
    REG_R_ME_MV_EDGE_HIST_Y0
        ME_MV_EDGE_HIST_Y0;                                     /* 0x000007A0 */
    REG_R_ME_MV_EDGE_HIST_Y1
        ME_MV_EDGE_HIST_Y1;                                     /* 0x000007A4 */
    REG_R_ME_MV_EDGE_HIST_Y2
        ME_MV_EDGE_HIST_Y2;                                     /* 0x000007A8 */
    REG_R_ME_MV_EDGE_HIST_Y3
        ME_MV_EDGE_HIST_Y3;                                     /* 0x000007AC */
    REG_R_ME_MV_EDGE_HIST_Y4
        ME_MV_EDGE_HIST_Y4;                                     /* 0x000007B0 */
    REG_R_ME_MV_EDGE_HIST_Y5
        ME_MV_EDGE_HIST_Y5;                                     /* 0x000007B4 */
    REG_R_ME_MV_EDGE_HIST_Y6
        ME_MV_EDGE_HIST_Y6;                                     /* 0x000007B8 */
    REG_R_ME_MV_EDGE_HIST_Y7
        ME_MV_EDGE_HIST_Y7;                                     /* 0x000007BC */
    REG_R_ME_RDMA_APL_STA
        ME_RDMA_APL_STA;                                        /* 0x000007C0 */
    UINT32
        rsv_07C4[15];                                 /* 0x000007C4..000007FF */
    REG_R_ME_ME_RUN_STA
        ME_ME_RUN_STA;                                          /* 0x00000800 */
    REG_R_ME_SMI_RD_CYC_STA
        ME_SMI_RD_CYC_STA;                                      /* 0x00000804 */
    REG_R_ME_SMI_WT_CYC_STA
        ME_SMI_WT_CYC_STA;                                      /* 0x00000808 */
    REG_R_ME_SMI_IF_STA
        ME_SMI_IF_STA;                                          /* 0x0000080C */
    REG_R_ME_CTRL_DBG0
        ME_CTRL_DBG0;                                           /* 0x00000810 */
    REG_R_ME_CTRL_DBG1
        ME_CTRL_DBG1;                                           /* 0x00000814 */
    REG_R_ME_CTRL_DBG2
        ME_CTRL_DBG2;                                           /* 0x00000818 */
    REG_R_ME_MV_CLUS_DBG
        ME_MV_CLUS_DBG;                                         /* 0x0000081C */
    REG_R_ME_MMG_CAND_DBG
        ME_MMG_CAND_DBG;                                        /* 0x00000820 */
    REG_R_ME_RDMA_CRC
        ME_RDMA_CRC;                                            /* 0x00000824 */
    REG_R_ME_WDMA_CRC
        ME_WDMA_CRC;                                            /* 0x00000828 */
    REG_R_ME_MVS_CRC
        ME_MVS_CRC;                                             /* 0x0000082C */
    REG_R_ME_MVP_CONF_DBG
        ME_MVP_CONF_DBG;                                        /* 0x00000830 */
    REG_R_ME_MVP_URZ_DBG
        ME_MVP_URZ_DBG;                                         /* 0x00000834 */
    REG_R_ME_MVP_SCAN_BUF_DBG
        ME_MVP_SCAN_BUF_DBG;                                    /* 0x00000838 */
    UINT32
        rsv_083C[113];                                /* 0x0000083C..000009FF */
    REG_R_ME_ME_ITUNE_PARAM
        ME_ME_ITUNE_PARAM;                                      /* 0x00000A00 */
    REG_R_ME_ME_ITUNE_CTRL
        ME_ME_ITUNE_CTRL;                                       /* 0x00000A04 */
    REG_R_ME_SLK_XOFF
        ME_SLK_XOFF;                                            /* 0x00000A08 */
    REG_R_ME_SLK_YOFF
        ME_SLK_YOFF;                                            /* 0x00000A0C */
    REG_R_ME_SLK_SIZE
        ME_SLK_SIZE;                                            /* 0x00000A10 */
    REG_R_ME_SLK_ITUNE_CTRL
        ME_SLK_ITUNE_CTRL;                                      /* 0x00000A14 */
    REG_R_ME_SLK_ITUNE_SIZE
        ME_SLK_ITUNE_SIZE;                                      /* 0x00000A18 */
};

/**
 * Mediatek camera ndg tuning setting
 * All the member of this structure are confidential
 */
struct mtk_img_uapi_regmap_raw_ndg {
    REG_R_NDG_RAN_0
        NDG_RAN_0;                                              /* 0x00000000 */
    REG_R_NDG_RAN_1
        NDG_RAN_1;                                              /* 0x00000004 */
    REG_R_NDG_RAN_2
        NDG_RAN_2;                                              /* 0x00000008 */
    REG_R_NDG_RAN_3
        NDG_RAN_3;                                              /* 0x0000000C */
    REG_R_NDG_CROP_X
        NDG_CROP_X;                                             /* 0x00000010 */
    REG_R_NDG_CROP_Y
        NDG_CROP_Y;                                             /* 0x00000014 */
    REG_R_NDG_ITUNE
        NDG_ITUNE;                                              /* 0x00000018 */
};

/**
 * Mediatek camera obc tuning setting
 * All the member of this structure are confidential
 */
struct mtk_img_uapi_regmap_raw_obc {
    REG_R_OBC_CTL
        OBC_CTL;                                                /* 0x00000000 */
    REG_R_OBC_DBS
        OBC_DBS;                                                /* 0x00000004 */
    REG_R_OBC_GRAY_BLD_0
        OBC_GRAY_BLD_0;                                         /* 0x00000008 */
    REG_R_OBC_GRAY_BLD_1
        OBC_GRAY_BLD_1;                                         /* 0x0000000C */
    REG_R_OBC_WBG_RB
        OBC_WBG_RB;                                             /* 0x00000010 */
    REG_R_OBC_WBG_G
        OBC_WBG_G;                                              /* 0x00000014 */
    REG_R_OBC_WBIG_RB
        OBC_WBIG_RB;                                            /* 0x00000018 */
    REG_R_OBC_WBIG_G
        OBC_WBIG_G;                                             /* 0x0000001C */
    REG_R_OBC_OBG_RB
        OBC_OBG_RB;                                             /* 0x00000020 */
    REG_R_OBC_OBG_G
        OBC_OBG_G;                                              /* 0x00000024 */
    REG_R_OBC_OFFSET_R
        OBC_OFFSET_R;                                           /* 0x00000028 */
    REG_R_OBC_OFFSET_GR
        OBC_OFFSET_GR;                                          /* 0x0000002C */
    REG_R_OBC_OFFSET_GB
        OBC_OFFSET_GB;                                          /* 0x00000030 */
    REG_R_OBC_OFFSET_B
        OBC_OFFSET_B;                                           /* 0x00000034 */
    REG_R_OBC_R_SUM_L
        OBC_R_SUM_L;                                            /* 0x00000038 */
    REG_R_OBC_R_SUM_H
        OBC_R_SUM_H;                                            /* 0x0000003C */
    REG_R_OBC_B_SUM_L
        OBC_B_SUM_L;                                            /* 0x00000040 */
    REG_R_OBC_B_SUM_H
        OBC_B_SUM_H;                                            /* 0x00000044 */
    REG_R_OBC_GR_SUM_L
        OBC_GR_SUM_L;                                           /* 0x00000048 */
    REG_R_OBC_GR_SUM_H
        OBC_GR_SUM_H;                                           /* 0x0000004C */
    REG_R_OBC_GB_SUM_L
        OBC_GB_SUM_L;                                           /* 0x00000050 */
    REG_R_OBC_GB_SUM_H
        OBC_GB_SUM_H;                                           /* 0x00000054 */
    REG_R_OBC_ACT_WIN_X
        OBC_ACT_WIN_X;                                          /* 0x00000058 */
    REG_R_OBC_ACT_WIN_Y
        OBC_ACT_WIN_Y;                                          /* 0x0000005C */
    REG_R_OBC_CMDL_ONLY_1
        OBC_CMDL_ONLY_1;                                        /* 0x00000060 */
};

/**
 * Mediatek camera qbpc tuning setting
 * All the member of this structure are confidential
 */
struct mtk_img_uapi_regmap_raw_qbpc {
    REG_R_QBPC_TBL_CTL
        QBPC_TBL_CTL;                                           /* 0x00000000 */
    REG_R_QBPC_DPD_CTL_1
        QBPC_DPD_CTL_1;                                         /* 0x00000004 */
    REG_R_QBPC_DPD_CTL_2
        QBPC_DPD_CTL_2;                                         /* 0x00000008 */
    REG_R_QBPC_RC_CTL_1
        QBPC_RC_CTL_1;                                          /* 0x0000000C */
    REG_R_QBPC_RC_CTL_2
        QBPC_RC_CTL_2;                                          /* 0x00000010 */
    REG_R_QBPC_BPD_CTL
        QBPC_BPD_CTL;                                           /* 0x00000014 */
    REG_R_QBPC_BPD_R1_CTL_1
        QBPC_BPD_R1_CTL_1;                                      /* 0x00000018 */
    REG_R_QBPC_BPD_R1_CTL_2
        QBPC_BPD_R1_CTL_2;                                      /* 0x0000001C */
    REG_R_QBPC_BPD_R1_CTL_3
        QBPC_BPD_R1_CTL_3;                                      /* 0x00000020 */
    REG_R_QBPC_BPD_R1_CTL_4
        QBPC_BPD_R1_CTL_4;                                      /* 0x00000024 */
    REG_R_QBPC_BPD_R1_CTL_5
        QBPC_BPD_R1_CTL_5;                                      /* 0x00000028 */
    REG_R_QBPC_BPD_R2_CTL_1
        QBPC_BPD_R2_CTL_1;                                      /* 0x0000002C */
    REG_R_QBPC_BPD_R2_CTL_2
        QBPC_BPD_R2_CTL_2;                                      /* 0x00000030 */
    REG_R_QBPC_BPD_R2_CTL_3
        QBPC_BPD_R2_CTL_3;                                      /* 0x00000034 */
    REG_R_QBPC_BPD_R2_CTL_4
        QBPC_BPD_R2_CTL_4;                                      /* 0x00000038 */
    REG_R_QBPC_BPD_R2_CTL_5
        QBPC_BPD_R2_CTL_5;                                      /* 0x0000003C */
    REG_R_QBPC_BPD_R3_CTL_1
        QBPC_BPD_R3_CTL_1;                                      /* 0x00000040 */
    REG_R_QBPC_BPD_R3_CTL_2
        QBPC_BPD_R3_CTL_2;                                      /* 0x00000044 */
    REG_R_QBPC_BPD_R3_CTL_3
        QBPC_BPD_R3_CTL_3;                                      /* 0x00000048 */
    REG_R_QBPC_BPD_R3_CTL_4
        QBPC_BPD_R3_CTL_4;                                      /* 0x0000004C */
    REG_R_QBPC_BPD_R3_CTL_5
        QBPC_BPD_R3_CTL_5;                                      /* 0x00000050 */
    REG_R_QBPC_BPD_R4_CTL_1
        QBPC_BPD_R4_CTL_1;                                      /* 0x00000054 */
    REG_R_QBPC_BPD_R4_CTL_2
        QBPC_BPD_R4_CTL_2;                                      /* 0x00000058 */
    REG_R_QBPC_BPD_R4_CTL_3
        QBPC_BPD_R4_CTL_3;                                      /* 0x0000005C */
    REG_R_QBPC_BPD_R4_CTL_4
        QBPC_BPD_R4_CTL_4;                                      /* 0x00000060 */
    REG_R_QBPC_BPD_R4_CTL_5
        QBPC_BPD_R4_CTL_5;                                      /* 0x00000064 */
    REG_R_QBPC_BPD_R5_CTL_1
        QBPC_BPD_R5_CTL_1;                                      /* 0x00000068 */
    REG_R_QBPC_DBG
        QBPC_DBG;                                               /* 0x0000006C */
    REG_R_QBPC_SPARE
        QBPC_SPARE;                                             /* 0x00000070 */
    REG_R_QBPC_TILE_EDGE
        QBPC_TILE_EDGE;                                         /* 0x00000074 */
    REG_R_QBPC_TILE_SIZE
        QBPC_TILE_SIZE;                                         /* 0x00000078 */
    REG_R_QBPC_TILE_OFFSET
        QBPC_TILE_OFFSET;                                       /* 0x0000007C */
};

/**
 * Mediatek camera qrm tuning setting
 * All the member of this structure are confidential
 */
struct mtk_img_uapi_regmap_raw_qrm {
    REG_R_QRM_GEN_CTL
        QRM_GEN_CTL;                                            /* 0x00000000 */
    REG_R_QRM_GPE_CTL1
        QRM_GPE_CTL1;                                           /* 0x00000004 */
    REG_R_QRM_GPE_CTL2
        QRM_GPE_CTL2;                                           /* 0x00000008 */
    REG_R_QRM_GPE_CTL3
        QRM_GPE_CTL3;                                           /* 0x0000000C */
    REG_R_QRM_OBC1
        QRM_OBC1;                                               /* 0x00000010 */
    REG_R_QRM_OBC2
        QRM_OBC2;                                               /* 0x00000014 */
    REG_R_QRM_OBC3
        QRM_OBC3;                                               /* 0x00000018 */
    REG_R_QRM_WBG1
        QRM_WBG1;                                               /* 0x0000001C */
    REG_R_QRM_WBG2
        QRM_WBG2;                                               /* 0x00000020 */
    REG_R_QRM_WBG3
        QRM_WBG3;                                               /* 0x00000024 */
    REG_R_QRM_WBG4
        QRM_WBG4;                                               /* 0x00000028 */
    REG_R_QRM_DBG
        QRM_DBG;                                                /* 0x0000002C */
    REG_R_QRM_SPARE
        QRM_SPARE;                                              /* 0x00000030 */
    REG_R_QRM_TILE_EDGE
        QRM_TILE_EDGE;                                          /* 0x00000034 */
    REG_R_QRM_TILE_SIZE
        QRM_TILE_SIZE;                                          /* 0x00000038 */
};

/**
 * Mediatek camera rec tuning setting
 * All the member of this structure are confidential
 */
struct mtk_img_uapi_regmap_raw_rec {
    REG_R_REC_CTRL
        REC_CTRL;                                               /* 0x00000000 */
    REG_R_REC_COR
        REC_COR;                                                /* 0x00000004 */
    REG_R_REC_URZ_Y_ISIZE
        REC_URZ_Y_ISIZE;                                        /* 0x00000008 */
    REG_R_REC_URZ_Y_OSIZE
        REC_URZ_Y_OSIZE;                                        /* 0x0000000C */
    REG_R_REC_URZ_Y_HSTEP
        REC_URZ_Y_HSTEP;                                        /* 0x00000010 */
    REG_R_REC_URZ_Y_VSTEP
        REC_URZ_Y_VSTEP;                                        /* 0x00000014 */
    REG_R_REC_URZ_Y_HOFST
        REC_URZ_Y_HOFST;                                        /* 0x00000018 */
    REG_R_REC_URZ_Y_VOFST
        REC_URZ_Y_VOFST;                                        /* 0x0000001C */
    REG_R_REC_URZ_C_ISIZE
        REC_URZ_C_ISIZE;                                        /* 0x00000020 */
    REG_R_REC_URZ_C_OSIZE
        REC_URZ_C_OSIZE;                                        /* 0x00000024 */
    REG_R_REC_URZ_C_HSTEP
        REC_URZ_C_HSTEP;                                        /* 0x00000028 */
    REG_R_REC_URZ_C_VSTEP
        REC_URZ_C_VSTEP;                                        /* 0x0000002C */
    REG_R_REC_URZ_C_HOFST
        REC_URZ_C_HOFST;                                        /* 0x00000030 */
    REG_R_REC_URZ_C_VOFST
        REC_URZ_C_VOFST;                                        /* 0x00000034 */
    REG_R_REC_ITUNE
        REC_ITUNE;                                              /* 0x00000038 */
};

/**
 * Mediatek camera rzh4n6t tuning setting
 * All the member of this structure are confidential
 */
struct mtk_img_uapi_regmap_raw_rzh4n6t {
    REG_R_RZH4N6T_RSZ_ENABLE
        RZH4N6T_RSZ_ENABLE;                                     /* 0x00000000 */
    REG_R_RZH4N6T_RSZ_CONTROL_1
        RZH4N6T_RSZ_CONTROL_1;                                  /* 0x00000004 */
    REG_R_RZH4N6T_RSZ_CONTROL_2
        RZH4N6T_RSZ_CONTROL_2;                                  /* 0x00000008 */
    REG_R_RZH4N6T_RSZ_INT_FLAG
        RZH4N6T_RSZ_INT_FLAG;                                   /* 0x0000000C */
    REG_R_RZH4N6T_RSZ_INPUT_IMAGE
        RZH4N6T_RSZ_INPUT_IMAGE;                                /* 0x00000010 */
    REG_R_RZH4N6T_RSZ_OUTPUT_IMAGE
        RZH4N6T_RSZ_OUTPUT_IMAGE;                               /* 0x00000014 */
    REG_R_RZH4N6T_RSZ_HORIZONTAL_COEFF_STEP
        RZH4N6T_RSZ_HORIZONTAL_COEFF_STEP;                      /* 0x00000018 */
    REG_R_RZH4N6T_RSZ_VERTICAL_COEFF_STEP
        RZH4N6T_RSZ_VERTICAL_COEFF_STEP;                        /* 0x0000001C */
    REG_R_RZH4N6T_RSZ_LUMA_HORIZONTAL_INTEGER_OFFSET
        RZH4N6T_RSZ_LUMA_HORIZONTAL_INTEGER_OFFSET;             /* 0x00000020 */
    REG_R_RZH4N6T_RSZ_LUMA_HORIZONTAL_SUBPIXEL_OFFSET
        RZH4N6T_RSZ_LUMA_HORIZONTAL_SUBPIXEL_OFFSET;            /* 0x00000024 */
    REG_R_RZH4N6T_RSZ_LUMA_VERTICAL_INTEGER_OFFSET
        RZH4N6T_RSZ_LUMA_VERTICAL_INTEGER_OFFSET;               /* 0x00000028 */
    REG_R_RZH4N6T_RSZ_LUMA_VERTICAL_SUBPIXEL_OFFSET
        RZH4N6T_RSZ_LUMA_VERTICAL_SUBPIXEL_OFFSET;              /* 0x0000002C */
    REG_R_RZH4N6T_RSZ_CHROMA_HORIZONTAL_INTEGER_OFFSET
        RZH4N6T_RSZ_CHROMA_HORIZONTAL_INTEGER_OFFSET;           /* 0x00000030 */
    REG_R_RZH4N6T_RSZ_CHROMA_HORIZONTAL_SUBPIXEL_OFFSET
        RZH4N6T_RSZ_CHROMA_HORIZONTAL_SUBPIXEL_OFFSET;          /* 0x00000034 */
    UINT32
        rsv_3038[2];                                  /* 0x00000038..0000003F */
    REG_R_RZH4N6T_RSZ_RSV
        RZH4N6T_RSZ_RSV;                                        /* 0x00000040 */
    REG_R_RZH4N6T_RSZ_DEBUG_SEL
        RZH4N6T_RSZ_DEBUG_SEL;                                  /* 0x00000044 */
    REG_R_RZH4N6T_RSZ_DEBUG
        RZH4N6T_RSZ_DEBUG;                                      /* 0x00000048 */
    REG_R_RZH4N6T_RSZ_TAP_ADAPT
        RZH4N6T_RSZ_TAP_ADAPT;                                  /* 0x0000004C */
    REG_R_RZH4N6T_RSZ_IBSE_SOFTCLIP
        RZH4N6T_RSZ_IBSE_SOFTCLIP;                              /* 0x00000050 */
    REG_R_RZH4N6T_RSZ_IBSE_YLEVEL_1
        RZH4N6T_RSZ_IBSE_YLEVEL_1;                              /* 0x00000054 */
    REG_R_RZH4N6T_RSZ_IBSE_YLEVEL_2
        RZH4N6T_RSZ_IBSE_YLEVEL_2;                              /* 0x00000058 */
    REG_R_RZH4N6T_RSZ_IBSE_YLEVEL_3
        RZH4N6T_RSZ_IBSE_YLEVEL_3;                              /* 0x0000005C */
    REG_R_RZH4N6T_RSZ_IBSE_YLEVEL_4
        RZH4N6T_RSZ_IBSE_YLEVEL_4;                              /* 0x00000060 */
    REG_R_RZH4N6T_RSZ_IBSE_YLEVEL_5
        RZH4N6T_RSZ_IBSE_YLEVEL_5;                              /* 0x00000064 */
    REG_R_RZH4N6T_RSZ_IBSE_GAINCONTROL_1
        RZH4N6T_RSZ_IBSE_GAINCONTROL_1;                         /* 0x00000068 */
    REG_R_RZH4N6T_RSZ_IBSE_GAINCONTROL_2
        RZH4N6T_RSZ_IBSE_GAINCONTROL_2;                         /* 0x0000006C */
    REG_R_RZH4N6T_RSZ_DEMO_IN_HMASK
        RZH4N6T_RSZ_DEMO_IN_HMASK;                              /* 0x00000070 */
    REG_R_RZH4N6T_RSZ_DEMO_IN_VMASK
        RZH4N6T_RSZ_DEMO_IN_VMASK;                              /* 0x00000074 */
    REG_R_RZH4N6T_RSZ_DEMO_OUT_HMASK
        RZH4N6T_RSZ_DEMO_OUT_HMASK;                             /* 0x00000078 */
    REG_R_RZH4N6T_RSZ_DEMO_OUT_VMASK
        RZH4N6T_RSZ_DEMO_OUT_VMASK;                             /* 0x0000007C */
    UINT32
        rsv_3080[28];                                 /* 0x00000080..000000EF */
    REG_R_RZH4N6T_RSZ_SHADOW_CTRL
        RZH4N6T_RSZ_SHADOW_CTRL;                                /* 0x000000F0 */
    UINT32
        rsv_30F4[2];                                  /* 0x000000F4..000000FB */
    REG_R_RZH4N6T_RSZ_ATPG
        RZH4N6T_RSZ_ATPG;                                       /* 0x000000FC */
    REG_R_RZH4N6T_PAT1_GEN_SET
        RZH4N6T_PAT1_GEN_SET;                                   /* 0x00000100 */
    REG_R_RZH4N6T_PAT1_GEN_FRM_SIZE
        RZH4N6T_PAT1_GEN_FRM_SIZE;                              /* 0x00000104 */
    REG_R_RZH4N6T_PAT1_GEN_COLOR0
        RZH4N6T_PAT1_GEN_COLOR0;                                /* 0x00000108 */
    REG_R_RZH4N6T_PAT1_GEN_COLOR1
        RZH4N6T_PAT1_GEN_COLOR1;                                /* 0x0000010C */
    REG_R_RZH4N6T_PAT1_GEN_COLOR2
        RZH4N6T_PAT1_GEN_COLOR2;                                /* 0x00000110 */
    REG_R_RZH4N6T_PAT1_GEN_POS
        RZH4N6T_PAT1_GEN_POS;                                   /* 0x00000114 */
    UINT32
        rsv_3118[3];                                  /* 0x00000118..00000123 */
    REG_R_RZH4N6T_PAT1_GEN_TILE_POS
        RZH4N6T_PAT1_GEN_TILE_POS;                              /* 0x00000124 */
    REG_R_RZH4N6T_PAT1_GEN_TILE_OV
        RZH4N6T_PAT1_GEN_TILE_OV;                               /* 0x00000128 */
    UINT32
        rsv_312C[53];                                 /* 0x0000012C..000001FF */
    REG_R_RZH4N6T_PAT2_GEN_SET
        RZH4N6T_PAT2_GEN_SET;                                   /* 0x00000200 */
    UINT32
        rsv_3204;                                               /* 0x00000204 */
    REG_R_RZH4N6T_PAT2_GEN_COLOR0
        RZH4N6T_PAT2_GEN_COLOR0;                                /* 0x00000208 */
    REG_R_RZH4N6T_PAT2_GEN_COLOR1
        RZH4N6T_PAT2_GEN_COLOR1;                                /* 0x0000020C */
    UINT32
        rsv_3210;                                               /* 0x00000210 */
    REG_R_RZH4N6T_PAT2_GEN_POS
        RZH4N6T_PAT2_GEN_POS;                                   /* 0x00000214 */
    REG_R_RZH4N6T_PAT2_GEN_CURSOR_RB0
        RZH4N6T_PAT2_GEN_CURSOR_RB0;                            /* 0x00000218 */
    REG_R_RZH4N6T_PAT2_GEN_CURSOR_RB1
        RZH4N6T_PAT2_GEN_CURSOR_RB1;                            /* 0x0000021C */
    UINT32
        rsv_3220;                                               /* 0x00000220 */
    REG_R_RZH4N6T_PAT2_GEN_TILE_POS
        RZH4N6T_PAT2_GEN_TILE_POS;                              /* 0x00000224 */
    REG_R_RZH4N6T_PAT2_GEN_TILE_OV
        RZH4N6T_PAT2_GEN_TILE_OV;                               /* 0x00000228 */
    REG_R_RZH4N6T_RSZ_ETC_CONTROL
        RZH4N6T_RSZ_ETC_CONTROL;                                /* 0x0000022C */
    REG_R_RZH4N6T_RSZ_ETC_SWITCH_MAX_MIN_1
        RZH4N6T_RSZ_ETC_SWITCH_MAX_MIN_1;                       /* 0x00000230 */
    REG_R_RZH4N6T_RSZ_ETC_SWITCH_MAX_MIN_2
        RZH4N6T_RSZ_ETC_SWITCH_MAX_MIN_2;                       /* 0x00000234 */
    REG_R_RZH4N6T_RSZ_ETC_RING_CONTROL
        RZH4N6T_RSZ_ETC_RING_CONTROL;                           /* 0x00000238 */
    REG_R_RZH4N6T_RSZ_ETC_RING_CONTROL_GAINCONTROL_1
        RZH4N6T_RSZ_ETC_RING_CONTROL_GAINCONTROL_1;             /* 0x0000023C */
    REG_R_RZH4N6T_RSZ_ETC_RING_CONTROL_GAINCONTROL_2
        RZH4N6T_RSZ_ETC_RING_CONTROL_GAINCONTROL_2;             /* 0x00000240 */
    REG_R_RZH4N6T_RSZ_ETC_RING_CONTROL_GAINCONTROL_3
        RZH4N6T_RSZ_ETC_RING_CONTROL_GAINCONTROL_3;             /* 0x00000244 */
    REG_R_RZH4N6T_RSZ_ETC_SIMILARITY_PROTECTION_GAINCONTROL_1
        RZH4N6T_RSZ_ETC_SIMILARITY_PROTECTION_GAINCONTROL_1;
                                                                /* 0x00000248 */
    REG_R_RZH4N6T_RSZ_ETC_SIMILARITY_PROTECTION_GAINCONTROL_2
        RZH4N6T_RSZ_ETC_SIMILARITY_PROTECTION_GAINCONTROL_2;
                                                                /* 0x0000024C */
    REG_R_RZH4N6T_RSZ_ETC_SIMILARITY_PROTECTION_GAINCONTROL_3
        RZH4N6T_RSZ_ETC_SIMILARITY_PROTECTION_GAINCONTROL_3;
                                                                /* 0x00000250 */
    REG_R_RZH4N6T_RSZ_ETC_BLEND
        RZH4N6T_RSZ_ETC_BLEND;                                  /* 0x00000254 */
    REG_R_RZH4N6T_RSZ_RESERVE
        RZH4N6T_RSZ_RESERVE;                                    /* 0x00000258 */
};

/**
 * Mediatek camera snrs tuning setting
 * All the member of this structure are confidential
 */
struct mtk_img_uapi_regmap_raw_snrs {
    REG_R_SNRS_TBL
        SNRS_TBL[256];                                /* 0x00000000..000003FC */
    REG_R_SNRS_CON1
        SNRS_CON1;                                              /* 0x00000400 */
    REG_R_SNRS_SM_EDGE
        SNRS_SM_EDGE;                                           /* 0x00000404 */
    REG_R_SNRS_YNLM
        SNRS_YNLM;                                              /* 0x00000408 */
    REG_R_SNRS_YIMP
        SNRS_YIMP;                                              /* 0x0000040C */
    REG_R_SNRS_YAD1
        SNRS_YAD1;                                              /* 0x00000410 */
    REG_R_SNRS_YAD2
        SNRS_YAD2;                                              /* 0x00000414 */
    REG_R_SNRS_IPC_VAR
        SNRS_IPC_VAR;                                           /* 0x00000418 */
    REG_R_SNRS_IPC_EDGE
        SNRS_IPC_EDGE;                                          /* 0x0000041C */
    REG_R_SNRS_Y4LUT1
        SNRS_Y4LUT1;                                            /* 0x00000420 */
    REG_R_SNRS_Y4LUT2
        SNRS_Y4LUT2;                                            /* 0x00000424 */
    REG_R_SNRS_Y4LUT3
        SNRS_Y4LUT3;                                            /* 0x00000428 */
    REG_R_SNRS_Y4LUT4
        SNRS_Y4LUT4;                                            /* 0x0000042C */
    REG_R_SNRS_Y4LUT5
        SNRS_Y4LUT5;                                            /* 0x00000430 */
    REG_R_SNRS_Y4LUT6
        SNRS_Y4LUT6;                                            /* 0x00000434 */
    REG_R_SNRS_Y4LUT7
        SNRS_Y4LUT7;                                            /* 0x00000438 */
    REG_R_SNRS_SLK1
        SNRS_SLK1;                                              /* 0x0000043C */
    REG_R_SNRS_SLK2
        SNRS_SLK2;                                              /* 0x00000440 */
    REG_R_SNRS_SLK3
        SNRS_SLK3;                                              /* 0x00000444 */
    REG_R_SNRS_SLK4
        SNRS_SLK4;                                              /* 0x00000448 */
    REG_R_SNRS_STD1
        SNRS_STD1;                                              /* 0x0000044C */
    REG_R_SNRS_ACT1
        SNRS_ACT1;                                              /* 0x00000450 */
    REG_R_SNRS_ACT2
        SNRS_ACT2;                                              /* 0x00000454 */
    REG_R_SNRS_STDCON1
        SNRS_STDCON1;                                           /* 0x00000458 */
    REG_R_SNRS_STDCON3
        SNRS_STDCON3;                                           /* 0x0000045C */
    REG_R_SNRS_STDCON4
        SNRS_STDCON4;                                           /* 0x00000460 */
    REG_R_SNRS_STDCON5
        SNRS_STDCON5;                                           /* 0x00000464 */
    REG_R_SNRS_STDCON6
        SNRS_STDCON6;                                           /* 0x00000468 */
    REG_R_SNRS_YLVL0
        SNRS_YLVL0;                                             /* 0x0000046C */
    REG_R_SNRS_YLVL1
        SNRS_YLVL1;                                             /* 0x00000470 */
    REG_R_SNRS_HF_COR
        SNRS_HF_COR;                                            /* 0x00000474 */
    REG_R_SNRS_HF_ACT4
        SNRS_HF_ACT4;                                           /* 0x00000478 */
    REG_R_SNRS_HF_ACT3
        SNRS_HF_ACT3;                                           /* 0x0000047C */
    REG_R_SNRS_HF_ACT2
        SNRS_HF_ACT2;                                           /* 0x00000480 */
    REG_R_SNRS_HF_ACT1
        SNRS_HF_ACT1;                                           /* 0x00000484 */
    REG_R_SNRS_HF_LUMA4
        SNRS_HF_LUMA4;                                          /* 0x00000488 */
    REG_R_SNRS_HF_LUMA3
        SNRS_HF_LUMA3;                                          /* 0x0000048C */
    REG_R_SNRS_HF_LUMA2
        SNRS_HF_LUMA2;                                          /* 0x00000490 */
    REG_R_SNRS_HF_LUMA1
        SNRS_HF_LUMA1;                                          /* 0x00000494 */
    REG_R_SNRS_ACTC
        SNRS_ACTC;                                              /* 0x00000498 */
    REG_R_SNRS_TILE_SIZE
        SNRS_TILE_SIZE;                                         /* 0x0000049C */
    REG_R_SNRS_RSV1
        SNRS_RSV1;                                              /* 0x000004A0 */
    REG_R_SNRS_SLK_CEN
        SNRS_SLK_CEN;                                           /* 0x000004A4 */
    REG_R_SNRS_SLK_RR_CON0
        SNRS_SLK_RR_CON0;                                       /* 0x000004A8 */
    REG_R_SNRS_SLK_RR_CON1
        SNRS_SLK_RR_CON1;                                       /* 0x000004AC */
    REG_R_SNRS_SLK_GAIN
        SNRS_SLK_GAIN;                                          /* 0x000004B0 */
    REG_R_SNRS_SLK_HRZ
        SNRS_SLK_HRZ;                                           /* 0x000004B4 */
    REG_R_SNRS_SLK_VRZ
        SNRS_SLK_VRZ;                                           /* 0x000004B8 */
    REG_R_SNRS_SLK_XOFF
        SNRS_SLK_XOFF;                                          /* 0x000004BC */
    REG_R_SNRS_SLK_YOFF
        SNRS_SLK_YOFF;                                          /* 0x000004C0 */
    REG_R_SNRS_SLK_SLP_CON0
        SNRS_SLK_SLP_CON0;                                      /* 0x000004C4 */
    REG_R_SNRS_SLK_SLP_CON1
        SNRS_SLK_SLP_CON1;                                      /* 0x000004C8 */
    REG_R_SNRS_SLK_SLP_CON2
        SNRS_SLK_SLP_CON2;                                      /* 0x000004CC */
    REG_R_SNRS_SLK_SLP_CON3
        SNRS_SLK_SLP_CON3;                                      /* 0x000004D0 */
    REG_R_SNRS_SLK_SIZE
        SNRS_SLK_SIZE;                                          /* 0x000004D4 */
    REG_R_SNRS_SLK_ITUNE_CTRL
        SNRS_SLK_ITUNE_CTRL;                                    /* 0x000004D8 */
    UINT32
        rsv_44DC;                                               /* 0x000004DC */
    REG_R_SNRS_SLK_ITUNE_SIZE
        SNRS_SLK_ITUNE_SIZE;                                    /* 0x000004E0 */
    REG_R_SNRS_CMODEL_ONLY_1
        SNRS_CMODEL_ONLY_1;                                     /* 0x000004E4 */
    REG_R_SNRS_CMODEL_ONLY_2
        SNRS_CMODEL_ONLY_2;                                     /* 0x000004E8 */
    REG_R_SNRS_CMODEL_ONLY_3
        SNRS_CMODEL_ONLY_3;                                     /* 0x000004EC */
    REG_R_SNRS_CMODEL_ONLY_4
        SNRS_CMODEL_ONLY_4;                                     /* 0x000004F0 */
};

/**
 * Mediatek camera snr tuning setting
 * All the member of this structure are confidential
 */
struct mtk_img_uapi_regmap_raw_snr {
    REG_R_SNR_TBL
        SNR_TBL[256];                                 /* 0x00000000..000003FC */
    REG_R_SNR_CON1
        SNR_CON1;                                               /* 0x00000400 */
    REG_R_SNR_SM_EDGE
        SNR_SM_EDGE;                                            /* 0x00000404 */
    REG_R_SNR_YNLM
        SNR_YNLM;                                               /* 0x00000408 */
    REG_R_SNR_YIMP
        SNR_YIMP;                                               /* 0x0000040C */
    REG_R_SNR_YAD1
        SNR_YAD1;                                               /* 0x00000410 */
    REG_R_SNR_YAD2
        SNR_YAD2;                                               /* 0x00000414 */
    REG_R_SNR_IPC_VAR
        SNR_IPC_VAR;                                            /* 0x00000418 */
    REG_R_SNR_IPC_EDGE
        SNR_IPC_EDGE;                                           /* 0x0000041C */
    REG_R_SNR_Y4LUT1
        SNR_Y4LUT1;                                             /* 0x00000420 */
    REG_R_SNR_Y4LUT2
        SNR_Y4LUT2;                                             /* 0x00000424 */
    REG_R_SNR_Y4LUT3
        SNR_Y4LUT3;                                             /* 0x00000428 */
    REG_R_SNR_Y4LUT4
        SNR_Y4LUT4;                                             /* 0x0000042C */
    REG_R_SNR_Y4LUT5
        SNR_Y4LUT5;                                             /* 0x00000430 */
    REG_R_SNR_Y4LUT6
        SNR_Y4LUT6;                                             /* 0x00000434 */
    REG_R_SNR_Y4LUT7
        SNR_Y4LUT7;                                             /* 0x00000438 */
    REG_R_SNR_SLK1
        SNR_SLK1;                                               /* 0x0000043C */
    REG_R_SNR_SLK2
        SNR_SLK2;                                               /* 0x00000440 */
    REG_R_SNR_SLK3
        SNR_SLK3;                                               /* 0x00000444 */
    REG_R_SNR_SLK4
        SNR_SLK4;                                               /* 0x00000448 */
    REG_R_SNR_STD1
        SNR_STD1;                                               /* 0x0000044C */
    REG_R_SNR_STD2
        SNR_STD2;                                               /* 0x00000450 */
    REG_R_SNR_ACT1
        SNR_ACT1;                                               /* 0x00000454 */
    REG_R_SNR_ACT2
        SNR_ACT2;                                               /* 0x00000458 */
    REG_R_SNR_STDCON1
        SNR_STDCON1;                                            /* 0x0000045C */
    REG_R_SNR_STDCON2
        SNR_STDCON2;                                            /* 0x00000460 */
    REG_R_SNR_STDCON3
        SNR_STDCON3;                                            /* 0x00000464 */
    REG_R_SNR_STDCON4
        SNR_STDCON4;                                            /* 0x00000468 */
    REG_R_SNR_STDCON5
        SNR_STDCON5;                                            /* 0x0000046C */
    REG_R_SNR_STDCON6
        SNR_STDCON6;                                            /* 0x00000470 */
    REG_R_SNR_CATH
        SNR_CATH;                                               /* 0x00000474 */
    REG_R_SNR_YLVL0
        SNR_YLVL0;                                              /* 0x00000478 */
    REG_R_SNR_YLVL1
        SNR_YLVL1;                                              /* 0x0000047C */
    REG_R_SNR_HF_COR
        SNR_HF_COR;                                             /* 0x00000480 */
    REG_R_SNR_HF_ACT4
        SNR_HF_ACT4;                                            /* 0x00000484 */
    REG_R_SNR_HF_ACT3
        SNR_HF_ACT3;                                            /* 0x00000488 */
    REG_R_SNR_HF_ACT2
        SNR_HF_ACT2;                                            /* 0x0000048C */
    REG_R_SNR_HF_ACT1
        SNR_HF_ACT1;                                            /* 0x00000490 */
    REG_R_SNR_HF_LUMA4
        SNR_HF_LUMA4;                                           /* 0x00000494 */
    REG_R_SNR_HF_LUMA3
        SNR_HF_LUMA3;                                           /* 0x00000498 */
    REG_R_SNR_HF_LUMA2
        SNR_HF_LUMA2;                                           /* 0x0000049C */
    REG_R_SNR_HF_LUMA1
        SNR_HF_LUMA1;                                           /* 0x000004A0 */
    REG_R_SNR_ACTC
        SNR_ACTC;                                               /* 0x000004A4 */
    REG_R_SNR_SKIN_CON
        SNR_SKIN_CON;                                           /* 0x000004A8 */
    REG_R_SNR_SKIN1_Y
        SNR_SKIN1_Y;                                            /* 0x000004AC */
    REG_R_SNR_SKIN1_U
        SNR_SKIN1_U;                                            /* 0x000004B0 */
    REG_R_SNR_SKIN1_V
        SNR_SKIN1_V;                                            /* 0x000004B4 */
    REG_R_SNR_SKIN2_Y
        SNR_SKIN2_Y;                                            /* 0x000004B8 */
    REG_R_SNR_SKIN2_U
        SNR_SKIN2_U;                                            /* 0x000004BC */
    REG_R_SNR_SKIN2_V
        SNR_SKIN2_V;                                            /* 0x000004C0 */
    REG_R_SNR_SKIN3_Y
        SNR_SKIN3_Y;                                            /* 0x000004C4 */
    REG_R_SNR_SKIN3_U
        SNR_SKIN3_U;                                            /* 0x000004C8 */
    REG_R_SNR_SKIN3_V
        SNR_SKIN3_V;                                            /* 0x000004CC */
    REG_R_SNR_TNR_GAIN1
        SNR_TNR_GAIN1;                                          /* 0x000004D0 */
    REG_R_SNR_TNR_GAIN2
        SNR_TNR_GAIN2;                                          /* 0x000004D4 */
    REG_R_SNR_TNR_GAIN3
        SNR_TNR_GAIN3;                                          /* 0x000004D8 */
    REG_R_SNR_TNR_GAIN4
        SNR_TNR_GAIN4;                                          /* 0x000004DC */
    REG_R_SNR_TNR_GAIN5
        SNR_TNR_GAIN5;                                          /* 0x000004E0 */
    REG_R_SNR_TNR_GAIN6
        SNR_TNR_GAIN6;                                          /* 0x000004E4 */
    REG_R_SNR_TILE_SIZE
        SNR_TILE_SIZE;                                          /* 0x000004E8 */
    REG_R_SNR_RSV1
        SNR_RSV1;                                               /* 0x000004EC */
    UINT32
        rsv_94F0[4];                                  /* 0x000004F0..000004FF */
    REG_R_SNR_SLK_CEN
        SNR_SLK_CEN;                                            /* 0x00000500 */
    REG_R_SNR_SLK_RR_CON0
        SNR_SLK_RR_CON0;                                        /* 0x00000504 */
    REG_R_SNR_SLK_RR_CON1
        SNR_SLK_RR_CON1;                                        /* 0x00000508 */
    REG_R_SNR_SLK_GAIN
        SNR_SLK_GAIN;                                           /* 0x0000050C */
    REG_R_SNR_SLK_HRZ
        SNR_SLK_HRZ;                                            /* 0x00000510 */
    REG_R_SNR_SLK_VRZ
        SNR_SLK_VRZ;                                            /* 0x00000514 */
    REG_R_SNR_SLK_XOFF
        SNR_SLK_XOFF;                                           /* 0x00000518 */
    REG_R_SNR_SLK_YOFF
        SNR_SLK_YOFF;                                           /* 0x0000051C */
    REG_R_SNR_SLK_SLP_CON0
        SNR_SLK_SLP_CON0;                                       /* 0x00000520 */
    REG_R_SNR_SLK_SLP_CON1
        SNR_SLK_SLP_CON1;                                       /* 0x00000524 */
    REG_R_SNR_SLK_SLP_CON2
        SNR_SLK_SLP_CON2;                                       /* 0x00000528 */
    REG_R_SNR_SLK_SLP_CON3
        SNR_SLK_SLP_CON3;                                       /* 0x0000052C */
    REG_R_SNR_SLK_SIZE
        SNR_SLK_SIZE;                                           /* 0x00000530 */
    REG_R_SNR_SLK_ITUNE_CTRL
        SNR_SLK_ITUNE_CTRL;                                     /* 0x00000534 */
    REG_R_SNR_SLK_ITUNE_SIZE
        SNR_SLK_ITUNE_SIZE;                                     /* 0x00000538 */
    UINT32
        rsv_953C;                                               /* 0x0000053C */
    REG_R_SNR_CMODEL_ONLY_1
        SNR_CMODEL_ONLY_1;                                      /* 0x00000540 */
    REG_R_SNR_CMODEL_ONLY_2
        SNR_CMODEL_ONLY_2;                                      /* 0x00000544 */
    REG_R_SNR_CMODEL_ONLY_3
        SNR_CMODEL_ONLY_3;                                      /* 0x00000548 */
    REG_R_SNR_CMODEL_ONLY_4
        SNR_CMODEL_ONLY_4;                                      /* 0x0000054C */
};

/**
 * Mediatek camera tcy tuning setting
 * All the member of this structure are confidential
 */
struct mtk_img_uapi_regmap_raw_tcy {
    REG_R_TCY_TC_G1
        TCY_TC_G1;                                              /* 0x00000000 */
    REG_R_TCY_TC_G2
        TCY_TC_G2;                                              /* 0x00000004 */
    REG_R_TCY_TC_G3
        TCY_TC_G3;                                              /* 0x00000008 */
    REG_R_TCY_TC_G4
        TCY_TC_G4;                                              /* 0x0000000C */
    REG_R_TCY_TC_G5
        TCY_TC_G5;                                              /* 0x00000010 */
    REG_R_TCY_TC_G6
        TCY_TC_G6;                                              /* 0x00000014 */
    REG_R_TCY_TC_G7
        TCY_TC_G7;                                              /* 0x00000018 */
    REG_R_TCY_TC_G8
        TCY_TC_G8;                                              /* 0x0000001C */
    REG_R_TCY_TC_G9
        TCY_TC_G9;                                              /* 0x00000020 */
    REG_R_TCY_TC_G10
        TCY_TC_G10;                                             /* 0x00000024 */
    REG_R_TCY_TC_G11
        TCY_TC_G11;                                             /* 0x00000028 */
    REG_R_TCY_TC_G12
        TCY_TC_G12;                                             /* 0x0000002C */
    REG_R_TCY_TC_G13
        TCY_TC_G13;                                             /* 0x00000030 */
    REG_R_TCY_TC_G14
        TCY_TC_G14;                                             /* 0x00000034 */
    REG_R_TCY_TC_G15
        TCY_TC_G15;                                             /* 0x00000038 */
    REG_R_TCY_TC_G16
        TCY_TC_G16;                                             /* 0x0000003C */
    REG_R_TCY_TC_G17
        TCY_TC_G17;                                             /* 0x00000040 */
    REG_R_TCY_TC_G18
        TCY_TC_G18;                                             /* 0x00000044 */
    REG_R_TCY_TC_G19
        TCY_TC_G19;                                             /* 0x00000048 */
    REG_R_TCY_TC_G20
        TCY_TC_G20;                                             /* 0x0000004C */
    REG_R_TCY_TC_G21
        TCY_TC_G21;                                             /* 0x00000050 */
    REG_R_TCY_TC_G22
        TCY_TC_G22;                                             /* 0x00000054 */
    REG_R_TCY_TC_G23
        TCY_TC_G23;                                             /* 0x00000058 */
    REG_R_TCY_TC_G24
        TCY_TC_G24;                                             /* 0x0000005C */
    REG_R_TCY_TC_G25
        TCY_TC_G25;                                             /* 0x00000060 */
    REG_R_TCY_TC_G26
        TCY_TC_G26;                                             /* 0x00000064 */
    REG_R_TCY_TC_G27
        TCY_TC_G27;                                             /* 0x00000068 */
    REG_R_TCY_TC_G28
        TCY_TC_G28;                                             /* 0x0000006C */
    REG_R_TCY_TC_G29
        TCY_TC_G29;                                             /* 0x00000070 */
    REG_R_TCY_TC_G30
        TCY_TC_G30;                                             /* 0x00000074 */
    REG_R_TCY_TC_G31
        TCY_TC_G31;                                             /* 0x00000078 */
    REG_R_TCY_TC_G32
        TCY_TC_G32;                                             /* 0x0000007C */
    REG_R_TCY_GAIN
        TCY_GAIN;                                               /* 0x00000080 */
    REG_R_TCY_TCY_RESET
        TCY_TCY_RESET;                                          /* 0x00000084 */
    REG_R_TCY_TCY_CFG
        TCY_TCY_CFG;                                            /* 0x00000088 */
    REG_R_TCY_TCY_STATUS
        TCY_TCY_STATUS;                                         /* 0x0000008C */
    REG_R_TCY_TCY_STATUS_C
        TCY_TCY_STATUS_C;                                       /* 0x00000090 */
    REG_R_TCY_TCY_INPUT_COUNT
        TCY_TCY_INPUT_COUNT;                                    /* 0x00000094 */
    REG_R_TCY_TCY_INPUT_COUNT_C
        TCY_TCY_INPUT_COUNT_C;                                  /* 0x00000098 */
    REG_R_TCY_TCY_OUTPUT_COUNT
        TCY_TCY_OUTPUT_COUNT;                                   /* 0x0000009C */
    REG_R_TCY_TCY_OUTPUT_COUNT_C
        TCY_TCY_OUTPUT_COUNT_C;                                 /* 0x000000A0 */
    REG_R_TCY_TCY_DUMMY_REG
        TCY_TCY_DUMMY_REG;                                      /* 0x000000A4 */
    REG_R_TCY_SIZE
        TCY_SIZE;                                               /* 0x000000A8 */
    REG_R_TCY_SIZE_C_CUSTOM
        TCY_SIZE_C_CUSTOM;                                      /* 0x000000AC */
};

/**
 * Mediatek camera tdshp tuning setting
 * All the member of this structure are confidential
 */
struct mtk_img_uapi_regmap_raw_tdshp {
    REG_R_TDSHP_TDSHP_TDSHP_00
        TDSHP_TDSHP_TDSHP_00;                                   /* 0x00000000 */
    REG_R_TDSHP_TDSHP_TDSHP_01
        TDSHP_TDSHP_TDSHP_01;                                   /* 0x00000004 */
    REG_R_TDSHP_TDSHP_TDSHP_02
        TDSHP_TDSHP_TDSHP_02;                                   /* 0x00000008 */
    REG_R_TDSHP_TDSHP_TDSHP_03
        TDSHP_TDSHP_TDSHP_03;                                   /* 0x0000000C */
    UINT32
        rsv_4010;                                               /* 0x00000010 */
    REG_R_TDSHP_TDSHP_TDSHP_05
        TDSHP_TDSHP_TDSHP_05;                                   /* 0x00000014 */
    REG_R_TDSHP_TDSHP_TDSHP_06
        TDSHP_TDSHP_TDSHP_06;                                   /* 0x00000018 */
    REG_R_TDSHP_TDSHP_TDSHP_07
        TDSHP_TDSHP_TDSHP_07;                                   /* 0x0000001C */
    REG_R_TDSHP_TDSHP_TDSHP_08
        TDSHP_TDSHP_TDSHP_08;                                   /* 0x00000020 */
    REG_R_TDSHP_TDSHP_TDSHP_09
        TDSHP_TDSHP_TDSHP_09;                                   /* 0x00000024 */
    UINT32
        rsv_4028[6];                                  /* 0x00000028..0000003F */
    REG_R_TDSHP_TDSHP_PBC_00
        TDSHP_TDSHP_PBC_00;                                     /* 0x00000040 */
    REG_R_TDSHP_TDSHP_PBC_01
        TDSHP_TDSHP_PBC_01;                                     /* 0x00000044 */
    REG_R_TDSHP_TDSHP_PBC_02
        TDSHP_TDSHP_PBC_02;                                     /* 0x00000048 */
    REG_R_TDSHP_TDSHP_PBC_03
        TDSHP_TDSHP_PBC_03;                                     /* 0x0000004C */
    REG_R_TDSHP_TDSHP_PBC_04
        TDSHP_TDSHP_PBC_04;                                     /* 0x00000050 */
    REG_R_TDSHP_TDSHP_PBC_05
        TDSHP_TDSHP_PBC_05;                                     /* 0x00000054 */
    REG_R_TDSHP_TDSHP_PBC_06
        TDSHP_TDSHP_PBC_06;                                     /* 0x00000058 */
    REG_R_TDSHP_TDSHP_PBC_07
        TDSHP_TDSHP_PBC_07;                                     /* 0x0000005C */
    REG_R_TDSHP_TDSHP_PBC_08
        TDSHP_TDSHP_PBC_08;                                     /* 0x00000060 */
    UINT32
        rsv_4064[31];                                 /* 0x00000064..000000DF */
    REG_R_TDSHP_TDSHP_C_BOOST_MAIN
        TDSHP_TDSHP_C_BOOST_MAIN;                               /* 0x000000E0 */
    REG_R_TDSHP_TDSHP_C_BOOST_MAIN_2
        TDSHP_TDSHP_C_BOOST_MAIN_2;                             /* 0x000000E4 */
    UINT32
        rsv_40E8[5];                                  /* 0x000000E8..000000FB */
    REG_R_TDSHP_TDSHP_TDSHP_ATPG
        TDSHP_TDSHP_TDSHP_ATPG;                                 /* 0x000000FC */
    REG_R_TDSHP_TDSHP_TDSHP_CTRL
        TDSHP_TDSHP_TDSHP_CTRL;                                 /* 0x00000100 */
    REG_R_TDSHP_TDSHP_TDSHP_INTEN
        TDSHP_TDSHP_TDSHP_INTEN;                                /* 0x00000104 */
    REG_R_TDSHP_TDSHP_TDSHP_INTSTA
        TDSHP_TDSHP_TDSHP_INTSTA;                               /* 0x00000108 */
    REG_R_TDSHP_TDSHP_TDSHP_STATUS
        TDSHP_TDSHP_TDSHP_STATUS;                               /* 0x0000010C */
    REG_R_TDSHP_TDSHP_TDSHP_CFG
        TDSHP_TDSHP_TDSHP_CFG;                                  /* 0x00000110 */
    REG_R_TDSHP_TDSHP_TDSHP_INPUT_COUNT
        TDSHP_TDSHP_TDSHP_INPUT_COUNT;                          /* 0x00000114 */
    REG_R_TDSHP_TDSHP_TDSHP_CHKSUM
        TDSHP_TDSHP_TDSHP_CHKSUM;                               /* 0x00000118 */
    REG_R_TDSHP_TDSHP_TDSHP_OUTPUT_COUNT
        TDSHP_TDSHP_TDSHP_OUTPUT_COUNT;                         /* 0x0000011C */
    REG_R_TDSHP_TDSHP_TDSHP_INPUT_SIZE
        TDSHP_TDSHP_TDSHP_INPUT_SIZE;                           /* 0x00000120 */
    REG_R_TDSHP_TDSHP_TDSHP_OUTPUT_OFFSET
        TDSHP_TDSHP_TDSHP_OUTPUT_OFFSET;                        /* 0x00000124 */
    REG_R_TDSHP_TDSHP_TDSHP_OUTPUT_SIZE
        TDSHP_TDSHP_TDSHP_OUTPUT_SIZE;                          /* 0x00000128 */
    REG_R_TDSHP_TDSHP_TDSHP_BLANK_WIDTH
        TDSHP_TDSHP_TDSHP_BLANK_WIDTH;                          /* 0x0000012C */
    REG_R_TDSHP_TDSHP_TDSHP_DEMO_HMASK
        TDSHP_TDSHP_TDSHP_DEMO_HMASK;                           /* 0x00000130 */
    REG_R_TDSHP_TDSHP_TDSHP_DEMO_VMASK
        TDSHP_TDSHP_TDSHP_DEMO_VMASK;                           /* 0x00000134 */
    UINT32
        rsv_4138[5];                                  /* 0x00000138..0000014B */
    REG_R_TDSHP_TDSHP_TDSHP_DUMMY_REG
        TDSHP_TDSHP_TDSHP_DUMMY_REG;                            /* 0x0000014C */
    UINT32
        rsv_4150[108];                                /* 0x00000150..000002FF */
    REG_R_TDSHP_TDSHP_EDF_GAIN_00
        TDSHP_TDSHP_EDF_GAIN_00;                                /* 0x00000300 */
    REG_R_TDSHP_TDSHP_EDF_GAIN_01
        TDSHP_TDSHP_EDF_GAIN_01;                                /* 0x00000304 */
    REG_R_TDSHP_TDSHP_EDF_GAIN_02
        TDSHP_TDSHP_EDF_GAIN_02;                                /* 0x00000308 */
    REG_R_TDSHP_TDSHP_EDF_GAIN_03
        TDSHP_TDSHP_EDF_GAIN_03;                                /* 0x0000030C */
    UINT32
        rsv_4310;                                               /* 0x00000310 */
    REG_R_TDSHP_TDSHP_EDF_GAIN_05
        TDSHP_TDSHP_EDF_GAIN_05;                                /* 0x00000314 */
    UINT32
        rsv_4318[2];                                  /* 0x00000318..0000031F */
    REG_R_TDSHP_TDSHP_TDSHP_10
        TDSHP_TDSHP_TDSHP_10;                                   /* 0x00000320 */
    REG_R_TDSHP_TDSHP_TDSHP_11
        TDSHP_TDSHP_TDSHP_11;                                   /* 0x00000324 */
    REG_R_TDSHP_TDSHP_TDSHP_12
        TDSHP_TDSHP_TDSHP_12;                                   /* 0x00000328 */
    REG_R_TDSHP_TDSHP_TDSHP_13
        TDSHP_TDSHP_TDSHP_13;                                   /* 0x0000032C */
    REG_R_TDSHP_TDSHP_TDSHP_PAT1_GEN_SET
        TDSHP_TDSHP_TDSHP_PAT1_GEN_SET;                         /* 0x00000330 */
    REG_R_TDSHP_TDSHP_TDSHP_PAT1_GEN_FRM_SIZE
        TDSHP_TDSHP_TDSHP_PAT1_GEN_FRM_SIZE;                    /* 0x00000334 */
    REG_R_TDSHP_TDSHP_TDSHP_PAT1_GEN_COLOR0
        TDSHP_TDSHP_TDSHP_PAT1_GEN_COLOR0;                      /* 0x00000338 */
    REG_R_TDSHP_TDSHP_TDSHP_PAT1_GEN_COLOR1
        TDSHP_TDSHP_TDSHP_PAT1_GEN_COLOR1;                      /* 0x0000033C */
    REG_R_TDSHP_TDSHP_TDSHP_PAT1_GEN_COLOR2
        TDSHP_TDSHP_TDSHP_PAT1_GEN_COLOR2;                      /* 0x00000340 */
    REG_R_TDSHP_TDSHP_TDSHP_PAT1_GEN_POS
        TDSHP_TDSHP_TDSHP_PAT1_GEN_POS;                         /* 0x00000344 */
    UINT32
        rsv_4348[3];                                  /* 0x00000348..00000353 */
    REG_R_TDSHP_TDSHP_TDSHP_PAT1_GEN_TILE_POS
        TDSHP_TDSHP_TDSHP_PAT1_GEN_TILE_POS;                    /* 0x00000354 */
    REG_R_TDSHP_TDSHP_TDSHP_PAT1_GEN_TILE_OV
        TDSHP_TDSHP_TDSHP_PAT1_GEN_TILE_OV;                     /* 0x00000358 */
    UINT32
        rsv_435C;                                               /* 0x0000035C */
    REG_R_TDSHP_TDSHP_TDSHP_PAT2_GEN_SET
        TDSHP_TDSHP_TDSHP_PAT2_GEN_SET;                         /* 0x00000360 */
    UINT32
        rsv_4364;                                               /* 0x00000364 */
    REG_R_TDSHP_TDSHP_TDSHP_PAT2_GEN_COLOR0
        TDSHP_TDSHP_TDSHP_PAT2_GEN_COLOR0;                      /* 0x00000368 */
    REG_R_TDSHP_TDSHP_TDSHP_PAT2_GEN_COLOR1
        TDSHP_TDSHP_TDSHP_PAT2_GEN_COLOR1;                      /* 0x0000036C */
    UINT32
        rsv_4370;                                               /* 0x00000370 */
    REG_R_TDSHP_TDSHP_TDSHP_PAT2_GEN_POS
        TDSHP_TDSHP_TDSHP_PAT2_GEN_POS;                         /* 0x00000374 */
    REG_R_TDSHP_TDSHP_TDSHP_PAT2_GEN_CURSOR_RB0
        TDSHP_TDSHP_TDSHP_PAT2_GEN_CURSOR_RB0;                  /* 0x00000378 */
    REG_R_TDSHP_TDSHP_TDSHP_PAT2_GEN_CURSOR_RB1
        TDSHP_TDSHP_TDSHP_PAT2_GEN_CURSOR_RB1;                  /* 0x0000037C */
    UINT32
        rsv_4380;                                               /* 0x00000380 */
    REG_R_TDSHP_TDSHP_TDSHP_PAT2_GEN_TILE_POS
        TDSHP_TDSHP_TDSHP_PAT2_GEN_TILE_POS;                    /* 0x00000384 */
    REG_R_TDSHP_TDSHP_TDSHP_PAT2_GEN_TILE_OV
        TDSHP_TDSHP_TDSHP_PAT2_GEN_TILE_OV;                     /* 0x00000388 */
    UINT32
        rsv_438C[61];                                 /* 0x0000038C..0000047F */
    REG_R_TDSHP_TDSHP_POST_YLEV_00
        TDSHP_TDSHP_POST_YLEV_00;                               /* 0x00000480 */
    REG_R_TDSHP_TDSHP_POST_YLEV_01
        TDSHP_TDSHP_POST_YLEV_01;                               /* 0x00000484 */
    REG_R_TDSHP_TDSHP_POST_YLEV_02
        TDSHP_TDSHP_POST_YLEV_02;                               /* 0x00000488 */
    REG_R_TDSHP_TDSHP_POST_YLEV_03
        TDSHP_TDSHP_POST_YLEV_03;                               /* 0x0000048C */
    REG_R_TDSHP_TDSHP_POST_YLEV_04
        TDSHP_TDSHP_POST_YLEV_04;                               /* 0x00000490 */
    UINT32
        rsv_4494[27];                                 /* 0x00000494..000004FF */
    REG_R_TDSHP_TDSHP_HFG_CTRL
        TDSHP_TDSHP_HFG_CTRL;                                   /* 0x00000500 */
    REG_R_TDSHP_TDSHP_HFG_RAN_0
        TDSHP_TDSHP_HFG_RAN_0;                                  /* 0x00000504 */
    REG_R_TDSHP_TDSHP_HFG_RAN_1
        TDSHP_TDSHP_HFG_RAN_1;                                  /* 0x00000508 */
    REG_R_TDSHP_TDSHP_HFG_RAN_2
        TDSHP_TDSHP_HFG_RAN_2;                                  /* 0x0000050C */
    REG_R_TDSHP_TDSHP_HFG_RAN_3
        TDSHP_TDSHP_HFG_RAN_3;                                  /* 0x00000510 */
    REG_R_TDSHP_TDSHP_HFG_RAN_4
        TDSHP_TDSHP_HFG_RAN_4;                                  /* 0x00000514 */
    REG_R_TDSHP_TDSHP_HFG_CROP_X
        TDSHP_TDSHP_HFG_CROP_X;                                 /* 0x00000518 */
    REG_R_TDSHP_TDSHP_HFG_CROP_Y
        TDSHP_TDSHP_HFG_CROP_Y;                                 /* 0x0000051C */
    UINT32
        rsv_4520;                                               /* 0x00000520 */
    REG_R_TDSHP_TDSHP_HFC_CON_0
        TDSHP_TDSHP_HFC_CON_0;                                  /* 0x00000524 */
    REG_R_TDSHP_TDSHP_HFC_LUMA_0
        TDSHP_TDSHP_HFC_LUMA_0;                                 /* 0x00000528 */
    REG_R_TDSHP_TDSHP_HFC_LUMA_1
        TDSHP_TDSHP_HFC_LUMA_1;                                 /* 0x0000052C */
    REG_R_TDSHP_TDSHP_HFC_LUMA_2
        TDSHP_TDSHP_HFC_LUMA_2;                                 /* 0x00000530 */
    REG_R_TDSHP_TDSHP_HFC_SLK_0
        TDSHP_TDSHP_HFC_SLK_0;                                  /* 0x00000534 */
    REG_R_TDSHP_TDSHP_HFC_SLK_1
        TDSHP_TDSHP_HFC_SLK_1;                                  /* 0x00000538 */
    REG_R_TDSHP_TDSHP_HFC_SLK_2
        TDSHP_TDSHP_HFC_SLK_2;                                  /* 0x0000053C */
    UINT32
        rsv_4540;                                               /* 0x00000540 */
    REG_R_TDSHP_TDSHP_SLK_CEN
        TDSHP_TDSHP_SLK_CEN;                                    /* 0x00000544 */
    REG_R_TDSHP_TDSHP_SLK_RR_CON0
        TDSHP_TDSHP_SLK_RR_CON0;                                /* 0x00000548 */
    REG_R_TDSHP_TDSHP_SLK_RR_CON1
        TDSHP_TDSHP_SLK_RR_CON1;                                /* 0x0000054C */
    REG_R_TDSHP_TDSHP_SLK_GAIN
        TDSHP_TDSHP_SLK_GAIN;                                   /* 0x00000550 */
    REG_R_TDSHP_TDSHP_SLK_HRZ
        TDSHP_TDSHP_SLK_HRZ;                                    /* 0x00000554 */
    REG_R_TDSHP_TDSHP_SLK_VRZ
        TDSHP_TDSHP_SLK_VRZ;                                    /* 0x00000558 */
    REG_R_TDSHP_TDSHP_SLK_XOFF
        TDSHP_TDSHP_SLK_XOFF;                                   /* 0x0000055C */
    REG_R_TDSHP_TDSHP_SLK_YOFF
        TDSHP_TDSHP_SLK_YOFF;                                   /* 0x00000560 */
    REG_R_TDSHP_TDSHP_SLK_SLP_CON0
        TDSHP_TDSHP_SLK_SLP_CON0;                               /* 0x00000564 */
    REG_R_TDSHP_TDSHP_SLK_SLP_CON1
        TDSHP_TDSHP_SLK_SLP_CON1;                               /* 0x00000568 */
    REG_R_TDSHP_TDSHP_SLK_SLP_CON2
        TDSHP_TDSHP_SLK_SLP_CON2;                               /* 0x0000056C */
    REG_R_TDSHP_TDSHP_SLK_SLP_CON3
        TDSHP_TDSHP_SLK_SLP_CON3;                               /* 0x00000570 */
    REG_R_TDSHP_TDSHP_SLK_SIZE
        TDSHP_TDSHP_SLK_SIZE;                                   /* 0x00000574 */
    UINT32
        rsv_4578[2];                                  /* 0x00000578..0000057F */
    REG_R_TDSHP_TDSHP_HFG_ROUGHNESS
        TDSHP_TDSHP_HFG_ROUGHNESS;                              /* 0x00000580 */
    UINT32
        rsv_4584[31];                                 /* 0x00000584..000005FF */
    REG_R_TDSHP_TDSHP_RESERVE
        TDSHP_TDSHP_RESERVE;                                    /* 0x00000600 */
    REG_R_TDSHP_TDSHP_SPEC_CTRL
        TDSHP_TDSHP_SPEC_CTRL;                                  /* 0x00000604 */
};

/**
 * Mediatek camera tncs tuning setting
 * All the member of this structure are confidential
 */
struct mtk_img_uapi_regmap_raw_tncs {
    REG_R_TNCS_GTMS_DRZS1N_OUT
        TNCS_GTMS_DRZS1N_OUT;                                   /* 0x00000000 */
    REG_R_TNCS_GTMS_SLM_DRZS1N_OUT
        TNCS_GTMS_SLM_DRZS1N_OUT;                               /* 0x00000004 */
    REG_R_TNCS_GTMS_HIST
        TNCS_GTMS_HIST;                                         /* 0x00000008 */
    REG_R_TNCS_BCES_DRZS1N_OUT
        TNCS_BCES_DRZS1N_OUT;                                   /* 0x0000000C */
    REG_R_TNCS_BCES_HIST
        TNCS_BCES_HIST;                                         /* 0x00000010 */
    REG_R_TNCS_BCES_DETAIL_CTRL
        TNCS_BCES_DETAIL_CTRL;                                  /* 0x00000014 */
    REG_R_TNCS_BCES_DETAIL_PXL
        TNCS_BCES_DETAIL_PXL;                                   /* 0x00000018 */
    REG_R_TNCS_BCES_DETAIL_RANGE
        TNCS_BCES_DETAIL_RANGE;                                 /* 0x0000001C */
    REG_R_TNCS_BCES_FLAT_HOR_VAR_1
        TNCS_BCES_FLAT_HOR_VAR_1;                               /* 0x00000020 */
    REG_R_TNCS_BCES_FLAT_HOR_VAR_2
        TNCS_BCES_FLAT_HOR_VAR_2;                               /* 0x00000024 */
    REG_R_TNCS_BCES_FLAT_HOR_VAR_3
        TNCS_BCES_FLAT_HOR_VAR_3;                               /* 0x00000028 */
    REG_R_TNCS_BCES_FLAT_APL_DIFF
        TNCS_BCES_FLAT_APL_DIFF;                                /* 0x0000002C */
    REG_R_TNCS_BCES_FLAT_APL_LINE
        TNCS_BCES_FLAT_APL_LINE;                                /* 0x00000030 */
    REG_R_TNCS_BCES_COLOR_SKIN_RG
        TNCS_BCES_COLOR_SKIN_RG;                                /* 0x00000034 */
    REG_R_TNCS_BCES_COLOR_SKIN_BG
        TNCS_BCES_COLOR_SKIN_BG;                                /* 0x00000038 */
    REG_R_TNCS_BCES_COLOR_SKIN_RB
        TNCS_BCES_COLOR_SKIN_RB;                                /* 0x0000003C */
    REG_R_TNCS_BCES_COLOR_SKIN_G
        TNCS_BCES_COLOR_SKIN_G;                                 /* 0x00000040 */
    REG_R_TNCS_BCES_COLOR_GREEN_RG
        TNCS_BCES_COLOR_GREEN_RG;                               /* 0x00000044 */
    REG_R_TNCS_BCES_COLOR_GREEN_BG
        TNCS_BCES_COLOR_GREEN_BG;                               /* 0x00000048 */
    REG_R_TNCS_BCES_COLOR_GREEN_RB
        TNCS_BCES_COLOR_GREEN_RB;                               /* 0x0000004C */
    REG_R_TNCS_BCES_COLOR_GREEN_G
        TNCS_BCES_COLOR_GREEN_G;                                /* 0x00000050 */
    REG_R_TNCS_GGM_LUT
        TNCS_GGM_LUT[256];                            /* 0x00000054..00000450 */
    REG_R_TNCS_GGM_CTRL
        TNCS_GGM_CTRL;                                          /* 0x00000454 */
    REG_R_TNCS_GTMS_DRZS1N_IN_SW
        TNCS_GTMS_DRZS1N_IN_SW;                                 /* 0x00000458 */
    REG_R_TNCS_GTMS_DRZS1N_CONTROL
        TNCS_GTMS_DRZS1N_CONTROL;                               /* 0x0000045C */
    REG_R_TNCS_GTMS_DRZS1N_HORI_STEP
        TNCS_GTMS_DRZS1N_HORI_STEP;                             /* 0x00000460 */
    REG_R_TNCS_GTMS_DRZS1N_VERT_STEP
        TNCS_GTMS_DRZS1N_VERT_STEP;                             /* 0x00000464 */
    REG_R_TNCS_GTMS_DRZS1N_HORI_INT_OFST
        TNCS_GTMS_DRZS1N_HORI_INT_OFST;                         /* 0x00000468 */
    REG_R_TNCS_GTMS_DRZS1N_HORI_SUB_OFST
        TNCS_GTMS_DRZS1N_HORI_SUB_OFST;                         /* 0x0000046C */
    REG_R_TNCS_GTMS_DRZS1N_VERT_INT_OFST
        TNCS_GTMS_DRZS1N_VERT_INT_OFST;                         /* 0x00000470 */
    REG_R_TNCS_GTMS_DRZS1N_VERT_SUB_OFST
        TNCS_GTMS_DRZS1N_VERT_SUB_OFST;                         /* 0x00000474 */
    REG_R_TNCS_GTMS_SLM_DRZS1N_IN_SW
        TNCS_GTMS_SLM_DRZS1N_IN_SW;                             /* 0x00000478 */
    REG_R_TNCS_GTMS_SLM_DRZS1N_CONTROL
        TNCS_GTMS_SLM_DRZS1N_CONTROL;                           /* 0x0000047C */
    REG_R_TNCS_GTMS_SLM_DRZS1N_HORI_STEP
        TNCS_GTMS_SLM_DRZS1N_HORI_STEP;                         /* 0x00000480 */
    REG_R_TNCS_GTMS_SLM_DRZS1N_VERT_STEP
        TNCS_GTMS_SLM_DRZS1N_VERT_STEP;                         /* 0x00000484 */
    REG_R_TNCS_GTMS_SLM_DRZS1N_HORI_INT_OFST
        TNCS_GTMS_SLM_DRZS1N_HORI_INT_OFST;                     /* 0x00000488 */
    REG_R_TNCS_GTMS_SLM_DRZS1N_HORI_SUB_OFST
        TNCS_GTMS_SLM_DRZS1N_HORI_SUB_OFST;                     /* 0x0000048C */
    REG_R_TNCS_GTMS_SLM_DRZS1N_VERT_INT_OFST
        TNCS_GTMS_SLM_DRZS1N_VERT_INT_OFST;                     /* 0x00000490 */
    REG_R_TNCS_GTMS_SLM_DRZS1N_VERT_SUB_OFST
        TNCS_GTMS_SLM_DRZS1N_VERT_SUB_OFST;                     /* 0x00000494 */
    REG_R_TNCS_GTMS_FD_START_SW
        TNCS_GTMS_FD_START_SW;                                  /* 0x00000498 */
    REG_R_TNCS_GTMS_FD_END_SW
        TNCS_GTMS_FD_END_SW;                                    /* 0x0000049C */
    REG_R_TNCS_BCES_DRZS1N_IN_SW
        TNCS_BCES_DRZS1N_IN_SW;                                 /* 0x000004A0 */
    REG_R_TNCS_BCES_DRZS1N_CONTROL
        TNCS_BCES_DRZS1N_CONTROL;                               /* 0x000004A4 */
    REG_R_TNCS_BCES_DRZS1N_HORI_STEP
        TNCS_BCES_DRZS1N_HORI_STEP;                             /* 0x000004A8 */
    REG_R_TNCS_BCES_DRZS1N_VERT_STEP
        TNCS_BCES_DRZS1N_VERT_STEP;                             /* 0x000004AC */
    REG_R_TNCS_BCES_DRZS1N_HORI_INT_OFST
        TNCS_BCES_DRZS1N_HORI_INT_OFST;                         /* 0x000004B0 */
    REG_R_TNCS_BCES_DRZS1N_HORI_SUB_OFST
        TNCS_BCES_DRZS1N_HORI_SUB_OFST;                         /* 0x000004B4 */
    REG_R_TNCS_BCES_DRZS1N_VERT_INT_OFST
        TNCS_BCES_DRZS1N_VERT_INT_OFST;                         /* 0x000004B8 */
    REG_R_TNCS_BCES_DRZS1N_VERT_SUB_OFST
        TNCS_BCES_DRZS1N_VERT_SUB_OFST;                         /* 0x000004BC */
    REG_R_TNCS_BCES_BLK_NUM_SW
        TNCS_BCES_BLK_NUM_SW;                                   /* 0x000004C0 */
    REG_R_TNCS_BCES_BLK_SIZE_SW
        TNCS_BCES_BLK_SIZE_SW;                                  /* 0x000004C4 */
    REG_R_TNCS_BCES_BLK_SIZE_2_SW
        TNCS_BCES_BLK_SIZE_2_SW;                                /* 0x000004C8 */
    REG_R_TNCS_BCES_BLK_LOG2_SIZE_SW
        TNCS_BCES_BLK_LOG2_SIZE_SW;                             /* 0x000004CC */
    REG_R_TNCS_BCES_BLK_BDY_SIZE_SW
        TNCS_BCES_BLK_BDY_SIZE_SW;                              /* 0x000004D0 */
    REG_R_TNCS_BCES_BLK_AREA
        TNCS_BCES_BLK_AREA;                                     /* 0x000004D4 */
    REG_R_TNCS_BCES_BLK_AREA_R
        TNCS_BCES_BLK_AREA_R;                                   /* 0x000004D8 */
    REG_R_TNCS_BCES_BLK_AREA_B
        TNCS_BCES_BLK_AREA_B;                                   /* 0x000004DC */
    REG_R_TNCS_BCES_BLK_AREA_C
        TNCS_BCES_BLK_AREA_C;                                   /* 0x000004E0 */
    REG_R_TNCS_BCES_BLK_AREA_MIN
        TNCS_BCES_BLK_AREA_MIN;                                 /* 0x000004E4 */
    REG_R_TNCS_BCES_BLK_AREA_MIN_R
        TNCS_BCES_BLK_AREA_MIN_R;                               /* 0x000004E8 */
    REG_R_TNCS_BCES_BLK_AREA_MIN_B
        TNCS_BCES_BLK_AREA_MIN_B;                               /* 0x000004EC */
    REG_R_TNCS_BCES_BLK_AREA_MIN_C
        TNCS_BCES_BLK_AREA_MIN_C;                               /* 0x000004F0 */
    REG_R_TNCS_CTRL
        TNCS_CTRL;                                              /* 0x000004F4 */
    REG_R_TNCS_GTMS_ACT_WIN_START_TILE
        TNCS_GTMS_ACT_WIN_START_TILE;                           /* 0x000004F8 */
    REG_R_TNCS_GTMS_ACT_WIN_END_TILE
        TNCS_GTMS_ACT_WIN_END_TILE;                             /* 0x000004FC */
    REG_R_TNCS_BCES_ACT_WIN_START_TILE
        TNCS_BCES_ACT_WIN_START_TILE;                           /* 0x00000500 */
    REG_R_TNCS_BCES_ACT_WIN_END_TILE
        TNCS_BCES_ACT_WIN_END_TILE;                             /* 0x00000504 */
    REG_R_TNCS_BCES_BLK_NUM_TILE
        TNCS_BCES_BLK_NUM_TILE;                                 /* 0x00000508 */
    REG_R_TNCS_BCES_BLK_CNT_TILE
        TNCS_BCES_BLK_CNT_TILE;                                 /* 0x0000050C */
    REG_R_TNCS_CMODEL_SW
        TNCS_CMODEL_SW;                                         /* 0x00000510 */
    REG_R_TNCS_CMODEL_DEBUG
        TNCS_CMODEL_DEBUG;                                      /* 0x00000514 */
    REG_R_TNCS_DFTC
        TNCS_DFTC;                                              /* 0x00000518 */
    REG_R_SPARE0
        SPARE0;                                                 /* 0x0000051C */
    REG_R_SPARE1
        SPARE1;                                                 /* 0x00000520 */
};

/**
 * Mediatek camera tnc tuning setting
 * All the member of this structure are confidential
 */
struct mtk_img_uapi_regmap_raw_tnc {
    REG_R_TNC_C3D_LUT
        TNC_C3D_LUT[729];                             /* 0x00000000..00000B60 */
    REG_R_TNC_C3D_CFG
        TNC_C3D_CFG;                                            /* 0x00000B64 */
    REG_R_TNC_C3D_RESET
        TNC_C3D_RESET;                                          /* 0x00000B68 */
    REG_R_TNC_C3D_INTEN
        TNC_C3D_INTEN;                                          /* 0x00000B6C */
    REG_R_TNC_C3D_INTSTA
        TNC_C3D_INTSTA;                                         /* 0x00000B70 */
    REG_R_TNC_C3D_STATUS
        TNC_C3D_STATUS;                                         /* 0x00000B74 */
    REG_R_TNC_C3D_INPUT_COUNT
        TNC_C3D_INPUT_COUNT;                                    /* 0x00000B78 */
    REG_R_TNC_C3D_OUTPUT_COUNT
        TNC_C3D_OUTPUT_COUNT;                                   /* 0x00000B7C */
    REG_R_TNC_C3D_CHKSUM
        TNC_C3D_CHKSUM;                                         /* 0x00000B80 */
    REG_R_TNC_C3D_TILE_SIZE
        TNC_C3D_TILE_SIZE;                                      /* 0x00000B84 */
    REG_R_TNC_C3D_SRAM_CFG
        TNC_C3D_SRAM_CFG;                                       /* 0x00000B88 */
    REG_R_TNC_C3D_SRAM_STATUS
        TNC_C3D_SRAM_STATUS;                                    /* 0x00000B8C */
    REG_R_TNC_C3D_DUMMY_REG
        TNC_C3D_DUMMY_REG;                                      /* 0x00000B90 */
    REG_R_TNC_C3D_ATPG
        TNC_C3D_ATPG;                                           /* 0x00000B94 */
    REG_R_TNC_C3D_SHADOW_CTRL
        TNC_C3D_SHADOW_CTRL;                                    /* 0x00000B98 */
    REG_R_TNC_C3D_C1D_000_001
        TNC_C3D_C1D_000_001;                                    /* 0x00000B9C */
    REG_R_TNC_C3D_C1D_002_003
        TNC_C3D_C1D_002_003;                                    /* 0x00000BA0 */
    REG_R_TNC_C3D_C1D_004_005
        TNC_C3D_C1D_004_005;                                    /* 0x00000BA4 */
    REG_R_TNC_C3D_C1D_006_007
        TNC_C3D_C1D_006_007;                                    /* 0x00000BA8 */
    REG_R_TNC_C3D_C1D_008_009
        TNC_C3D_C1D_008_009;                                    /* 0x00000BAC */
    REG_R_TNC_C3D_C1D_010_011
        TNC_C3D_C1D_010_011;                                    /* 0x00000BB0 */
    REG_R_TNC_C3D_C1D_012_013
        TNC_C3D_C1D_012_013;                                    /* 0x00000BB4 */
    REG_R_TNC_C3D_C1D_014_015
        TNC_C3D_C1D_014_015;                                    /* 0x00000BB8 */
    REG_R_TNC_C3D_C1D_016_017
        TNC_C3D_C1D_016_017;                                    /* 0x00000BBC */
    REG_R_TNC_C3D_C1D_018_019
        TNC_C3D_C1D_018_019;                                    /* 0x00000BC0 */
    REG_R_TNC_C3D_C1D_020_021
        TNC_C3D_C1D_020_021;                                    /* 0x00000BC4 */
    REG_R_TNC_C3D_C1D_022_023
        TNC_C3D_C1D_022_023;                                    /* 0x00000BC8 */
    REG_R_TNC_C3D_C1D_024_025
        TNC_C3D_C1D_024_025;                                    /* 0x00000BCC */
    REG_R_TNC_C3D_C1D_026_027
        TNC_C3D_C1D_026_027;                                    /* 0x00000BD0 */
    REG_R_TNC_C3D_C1D_028_029
        TNC_C3D_C1D_028_029;                                    /* 0x00000BD4 */
    REG_R_TNC_C3D_C1D_030_031
        TNC_C3D_C1D_030_031;                                    /* 0x00000BD8 */
    UINT32
        rsv_5BDC;                                               /* 0x00000BDC */
    REG_R_TNC_C3D_LFSR_CFG
        TNC_C3D_LFSR_CFG;                                       /* 0x00000BE0 */
    REG_R_TNC_C3D_LFSR_SEED
        TNC_C3D_LFSR_SEED;                                      /* 0x00000BE4 */
    UINT32
        rsv_5BE8[6];                                  /* 0x00000BE8..00000BFF */
    REG_R_TNC_LMC_CFG
        TNC_LMC_CFG;                                            /* 0x00000C00 */
    REG_R_TNC_LMC_W1_R_0
        TNC_LMC_W1_R_0;                                         /* 0x00000C04 */
    REG_R_TNC_LMC_W1_R_1
        TNC_LMC_W1_R_1;                                         /* 0x00000C08 */
    REG_R_TNC_LMC_W1_R_2
        TNC_LMC_W1_R_2;                                         /* 0x00000C0C */
    REG_R_TNC_LMC_W1_R_3
        TNC_LMC_W1_R_3;                                         /* 0x00000C10 */
    REG_R_TNC_LMC_W1_R_4
        TNC_LMC_W1_R_4;                                         /* 0x00000C14 */
    REG_R_TNC_LMC_W1_G_0
        TNC_LMC_W1_G_0;                                         /* 0x00000C18 */
    REG_R_TNC_LMC_W1_G_1
        TNC_LMC_W1_G_1;                                         /* 0x00000C1C */
    REG_R_TNC_LMC_W1_G_2
        TNC_LMC_W1_G_2;                                         /* 0x00000C20 */
    REG_R_TNC_LMC_W1_G_3
        TNC_LMC_W1_G_3;                                         /* 0x00000C24 */
    REG_R_TNC_LMC_W1_G_4
        TNC_LMC_W1_G_4;                                         /* 0x00000C28 */
    REG_R_TNC_LMC_W1_B_0
        TNC_LMC_W1_B_0;                                         /* 0x00000C2C */
    REG_R_TNC_LMC_W1_B_1
        TNC_LMC_W1_B_1;                                         /* 0x00000C30 */
    REG_R_TNC_LMC_W1_B_2
        TNC_LMC_W1_B_2;                                         /* 0x00000C34 */
    REG_R_TNC_LMC_W1_B_3
        TNC_LMC_W1_B_3;                                         /* 0x00000C38 */
    REG_R_TNC_LMC_W1_B_4
        TNC_LMC_W1_B_4;                                         /* 0x00000C3C */
    REG_R_TNC_LMC_W2_R_0
        TNC_LMC_W2_R_0;                                         /* 0x00000C40 */
    REG_R_TNC_LMC_W2_R_1
        TNC_LMC_W2_R_1;                                         /* 0x00000C44 */
    REG_R_TNC_LMC_W2_R_2
        TNC_LMC_W2_R_2;                                         /* 0x00000C48 */
    REG_R_TNC_LMC_W2_R_3
        TNC_LMC_W2_R_3;                                         /* 0x00000C4C */
    REG_R_TNC_LMC_W2_R_4
        TNC_LMC_W2_R_4;                                         /* 0x00000C50 */
    REG_R_TNC_LMC_W2_G_0
        TNC_LMC_W2_G_0;                                         /* 0x00000C54 */
    REG_R_TNC_LMC_W2_G_1
        TNC_LMC_W2_G_1;                                         /* 0x00000C58 */
    REG_R_TNC_LMC_W2_G_2
        TNC_LMC_W2_G_2;                                         /* 0x00000C5C */
    REG_R_TNC_LMC_W2_G_3
        TNC_LMC_W2_G_3;                                         /* 0x00000C60 */
    REG_R_TNC_LMC_W2_G_4
        TNC_LMC_W2_G_4;                                         /* 0x00000C64 */
    REG_R_TNC_LMC_W2_B_0
        TNC_LMC_W2_B_0;                                         /* 0x00000C68 */
    REG_R_TNC_LMC_W2_B_1
        TNC_LMC_W2_B_1;                                         /* 0x00000C6C */
    REG_R_TNC_LMC_W2_B_2
        TNC_LMC_W2_B_2;                                         /* 0x00000C70 */
    REG_R_TNC_LMC_W2_B_3
        TNC_LMC_W2_B_3;                                         /* 0x00000C74 */
    REG_R_TNC_LMC_W2_B_4
        TNC_LMC_W2_B_4;                                         /* 0x00000C78 */
    REG_R_TNC_LMC_W3_R_0
        TNC_LMC_W3_R_0;                                         /* 0x00000C7C */
    REG_R_TNC_LMC_W3_R_1
        TNC_LMC_W3_R_1;                                         /* 0x00000C80 */
    REG_R_TNC_LMC_W3_R_2
        TNC_LMC_W3_R_2;                                         /* 0x00000C84 */
    REG_R_TNC_LMC_W3_R_3
        TNC_LMC_W3_R_3;                                         /* 0x00000C88 */
    REG_R_TNC_LMC_W3_R_4
        TNC_LMC_W3_R_4;                                         /* 0x00000C8C */
    REG_R_TNC_LMC_W3_G_0
        TNC_LMC_W3_G_0;                                         /* 0x00000C90 */
    REG_R_TNC_LMC_W3_G_1
        TNC_LMC_W3_G_1;                                         /* 0x00000C94 */
    REG_R_TNC_LMC_W3_G_2
        TNC_LMC_W3_G_2;                                         /* 0x00000C98 */
    REG_R_TNC_LMC_W3_G_3
        TNC_LMC_W3_G_3;                                         /* 0x00000C9C */
    REG_R_TNC_LMC_W3_G_4
        TNC_LMC_W3_G_4;                                         /* 0x00000CA0 */
    REG_R_TNC_LMC_W3_B_0
        TNC_LMC_W3_B_0;                                         /* 0x00000CA4 */
    REG_R_TNC_LMC_W3_B_1
        TNC_LMC_W3_B_1;                                         /* 0x00000CA8 */
    REG_R_TNC_LMC_W3_B_2
        TNC_LMC_W3_B_2;                                         /* 0x00000CAC */
    REG_R_TNC_LMC_W3_B_3
        TNC_LMC_W3_B_3;                                         /* 0x00000CB0 */
    REG_R_TNC_LMC_W3_B_4
        TNC_LMC_W3_B_4;                                         /* 0x00000CB4 */
    REG_R_TNC_LMC_RESET
        TNC_LMC_RESET;                                          /* 0x00000CB8 */
    REG_R_TNC_LMC_INTEN
        TNC_LMC_INTEN;                                          /* 0x00000CBC */
    REG_R_TNC_LMC_INTSTA
        TNC_LMC_INTSTA;                                         /* 0x00000CC0 */
    REG_R_TNC_LMC_STATUS
        TNC_LMC_STATUS;                                         /* 0x00000CC4 */
    REG_R_TNC_LMC_INPUT_COUNT
        TNC_LMC_INPUT_COUNT;                                    /* 0x00000CC8 */
    REG_R_TNC_LMC_OUTPUT_COUNT
        TNC_LMC_OUTPUT_COUNT;                                   /* 0x00000CCC */
    REG_R_TNC_LMC_CHKSUM
        TNC_LMC_CHKSUM;                                         /* 0x00000CD0 */
    REG_R_TNC_LMC_TILE_SIZE
        TNC_LMC_TILE_SIZE;                                      /* 0x00000CD4 */
    REG_R_TNC_LMC_DUMMY_REG
        TNC_LMC_DUMMY_REG;                                      /* 0x00000CD8 */
    REG_R_TNC_LMC_ATPG
        TNC_LMC_ATPG;                                           /* 0x00000CDC */
    REG_R_TNC_LMC_SHADOW_CTRL
        TNC_LMC_SHADOW_CTRL;                                    /* 0x00000CE0 */
    UINT32
        rsv_5CE4[7];                                  /* 0x00000CE4..00000CFF */
    REG_R_TNC_DIP_COLOR_CFG_MAIN
        TNC_DIP_COLOR_CFG_MAIN;                                 /* 0x00000D00 */
    REG_R_TNC_DIP_COLOR_PXL_CNT_MAIN
        TNC_DIP_COLOR_PXL_CNT_MAIN;                             /* 0x00000D04 */
    REG_R_TNC_DIP_COLOR_LINE_CNT_MAIN
        TNC_DIP_COLOR_LINE_CNT_MAIN;                            /* 0x00000D08 */
    REG_R_TNC_DIP_COLOR_WIN_X_MAIN
        TNC_DIP_COLOR_WIN_X_MAIN;                               /* 0x00000D0C */
    REG_R_TNC_DIP_COLOR_WIN_Y_MAIN
        TNC_DIP_COLOR_WIN_Y_MAIN;                               /* 0x00000D10 */
    REG_R_TNC_DIP_COLOR_TIMING_DETECTION_0
        TNC_DIP_COLOR_TIMING_DETECTION_0;                       /* 0x00000D14 */
    REG_R_TNC_DIP_COLOR_TIMING_DETECTION_1
        TNC_DIP_COLOR_TIMING_DETECTION_1;                       /* 0x00000D18 */
    REG_R_TNC_DIP_COLOR_DBG_CFG_MAIN
        TNC_DIP_COLOR_DBG_CFG_MAIN;                             /* 0x00000D1C */
    REG_R_TNC_DIP_COLOR_C_BOOST_MAIN
        TNC_DIP_COLOR_C_BOOST_MAIN;                             /* 0x00000D20 */
    REG_R_TNC_DIP_COLOR_C_BOOST_MAIN_2
        TNC_DIP_COLOR_C_BOOST_MAIN_2;                           /* 0x00000D24 */
    REG_R_TNC_DIP_COLOR_LUMA_ADJ
        TNC_DIP_COLOR_LUMA_ADJ;                                 /* 0x00000D28 */
    REG_R_TNC_DIP_COLOR_G_PIC_ADJ_MAIN_1
        TNC_DIP_COLOR_G_PIC_ADJ_MAIN_1;                         /* 0x00000D2C */
    REG_R_TNC_DIP_COLOR_G_PIC_ADJ_MAIN_2
        TNC_DIP_COLOR_G_PIC_ADJ_MAIN_2;                         /* 0x00000D30 */
    REG_R_TNC_DIP_COLOR_POS_MAIN
        TNC_DIP_COLOR_POS_MAIN;                                 /* 0x00000D34 */
    REG_R_TNC_DIP_COLOR_INK_DATA_MAIN
        TNC_DIP_COLOR_INK_DATA_MAIN;                            /* 0x00000D38 */
    REG_R_TNC_DIP_COLOR_INK_DATA_MAIN_CR
        TNC_DIP_COLOR_INK_DATA_MAIN_CR;                         /* 0x00000D3C */
    REG_R_TNC_DIP_COLOR_CAP_IN_DATA_MAIN
        TNC_DIP_COLOR_CAP_IN_DATA_MAIN;                         /* 0x00000D40 */
    REG_R_TNC_DIP_COLOR_CAP_IN_DATA_MAIN_CR
        TNC_DIP_COLOR_CAP_IN_DATA_MAIN_CR;                      /* 0x00000D44 */
    REG_R_TNC_DIP_COLOR_CAP_OUT_DATA_MAIN
        TNC_DIP_COLOR_CAP_OUT_DATA_MAIN;                        /* 0x00000D48 */
    REG_R_TNC_DIP_COLOR_CAP_OUT_DATA_MAIN_CR
        TNC_DIP_COLOR_CAP_OUT_DATA_MAIN_CR;                     /* 0x00000D4C */
    REG_R_TNC_DIP_COLOR_Y_SLOPE_1_0_MAIN
        TNC_DIP_COLOR_Y_SLOPE_1_0_MAIN;                         /* 0x00000D50 */
    REG_R_TNC_DIP_COLOR_Y_SLOPE_3_2_MAIN
        TNC_DIP_COLOR_Y_SLOPE_3_2_MAIN;                         /* 0x00000D54 */
    REG_R_TNC_DIP_COLOR_Y_SLOPE_5_4_MAIN
        TNC_DIP_COLOR_Y_SLOPE_5_4_MAIN;                         /* 0x00000D58 */
    REG_R_TNC_DIP_COLOR_Y_SLOPE_7_6_MAIN
        TNC_DIP_COLOR_Y_SLOPE_7_6_MAIN;                         /* 0x00000D5C */
    REG_R_TNC_DIP_COLOR_Y_SLOPE_9_8_MAIN
        TNC_DIP_COLOR_Y_SLOPE_9_8_MAIN;                         /* 0x00000D60 */
    REG_R_TNC_DIP_COLOR_Y_SLOPE_11_10_MAIN
        TNC_DIP_COLOR_Y_SLOPE_11_10_MAIN;                       /* 0x00000D64 */
    REG_R_TNC_DIP_COLOR_Y_SLOPE_13_12_MAIN
        TNC_DIP_COLOR_Y_SLOPE_13_12_MAIN;                       /* 0x00000D68 */
    REG_R_TNC_DIP_COLOR_Y_SLOPE_15_14_MAIN
        TNC_DIP_COLOR_Y_SLOPE_15_14_MAIN;                       /* 0x00000D6C */
    REG_R_TNC_DIP_COLOR_LOCAL_HUE_CD_0
        TNC_DIP_COLOR_LOCAL_HUE_CD_0;                           /* 0x00000D70 */
    REG_R_TNC_DIP_COLOR_LOCAL_HUE_CD_1
        TNC_DIP_COLOR_LOCAL_HUE_CD_1;                           /* 0x00000D74 */
    REG_R_TNC_DIP_COLOR_LOCAL_HUE_CD_2
        TNC_DIP_COLOR_LOCAL_HUE_CD_2;                           /* 0x00000D78 */
    REG_R_TNC_DIP_COLOR_LOCAL_HUE_CD_3
        TNC_DIP_COLOR_LOCAL_HUE_CD_3;                           /* 0x00000D7C */
    REG_R_TNC_DIP_COLOR_LOCAL_HUE_CD_4
        TNC_DIP_COLOR_LOCAL_HUE_CD_4;                           /* 0x00000D80 */
    REG_R_TNC_DIP_COLOR_TWO_D_WINDOW_1
        TNC_DIP_COLOR_TWO_D_WINDOW_1;                           /* 0x00000D84 */
    REG_R_TNC_DIP_COLOR_TWO_D_W1_RESULT
        TNC_DIP_COLOR_TWO_D_W1_RESULT;                          /* 0x00000D88 */
    REG_R_TNC_DIP_COLOR_SAT_HIST_X_CFG_MAIN
        TNC_DIP_COLOR_SAT_HIST_X_CFG_MAIN;                      /* 0x00000D8C */
    REG_R_TNC_DIP_COLOR_SAT_HIST_Y_CFG_MAIN
        TNC_DIP_COLOR_SAT_HIST_Y_CFG_MAIN;                      /* 0x00000D90 */
    REG_R_TNC_DIP_COLOR_BWS_2
        TNC_DIP_COLOR_BWS_2;                                    /* 0x00000D94 */
    REG_R_TNC_DIP_COLOR_CRC_0
        TNC_DIP_COLOR_CRC_0;                                    /* 0x00000D98 */
    REG_R_TNC_DIP_COLOR_CRC_1
        TNC_DIP_COLOR_CRC_1;                                    /* 0x00000D9C */
    REG_R_TNC_DIP_COLOR_CRC_2
        TNC_DIP_COLOR_CRC_2;                                    /* 0x00000DA0 */
    REG_R_TNC_DIP_COLOR_CRC_3
        TNC_DIP_COLOR_CRC_3;                                    /* 0x00000DA4 */
    REG_R_TNC_DIP_COLOR_CRC_4
        TNC_DIP_COLOR_CRC_4;                                    /* 0x00000DA8 */
    REG_R_TNC_DIP_COLOR_PARTIAL_SAT_GAIN1_0
        TNC_DIP_COLOR_PARTIAL_SAT_GAIN1_0;                      /* 0x00000DAC */
    REG_R_TNC_DIP_COLOR_PARTIAL_SAT_GAIN1_1
        TNC_DIP_COLOR_PARTIAL_SAT_GAIN1_1;                      /* 0x00000DB0 */
    REG_R_TNC_DIP_COLOR_PARTIAL_SAT_GAIN1_2
        TNC_DIP_COLOR_PARTIAL_SAT_GAIN1_2;                      /* 0x00000DB4 */
    REG_R_TNC_DIP_COLOR_PARTIAL_SAT_GAIN1_3
        TNC_DIP_COLOR_PARTIAL_SAT_GAIN1_3;                      /* 0x00000DB8 */
    REG_R_TNC_DIP_COLOR_PARTIAL_SAT_GAIN1_4
        TNC_DIP_COLOR_PARTIAL_SAT_GAIN1_4;                      /* 0x00000DBC */
    REG_R_TNC_DIP_COLOR_PARTIAL_SAT_GAIN2_0
        TNC_DIP_COLOR_PARTIAL_SAT_GAIN2_0;                      /* 0x00000DC0 */
    REG_R_TNC_DIP_COLOR_PARTIAL_SAT_GAIN2_1
        TNC_DIP_COLOR_PARTIAL_SAT_GAIN2_1;                      /* 0x00000DC4 */
    REG_R_TNC_DIP_COLOR_PARTIAL_SAT_GAIN2_2
        TNC_DIP_COLOR_PARTIAL_SAT_GAIN2_2;                      /* 0x00000DC8 */
    REG_R_TNC_DIP_COLOR_PARTIAL_SAT_GAIN2_3
        TNC_DIP_COLOR_PARTIAL_SAT_GAIN2_3;                      /* 0x00000DCC */
    REG_R_TNC_DIP_COLOR_PARTIAL_SAT_GAIN2_4
        TNC_DIP_COLOR_PARTIAL_SAT_GAIN2_4;                      /* 0x00000DD0 */
    REG_R_TNC_DIP_COLOR_PARTIAL_SAT_GAIN3_0
        TNC_DIP_COLOR_PARTIAL_SAT_GAIN3_0;                      /* 0x00000DD4 */
    REG_R_TNC_DIP_COLOR_PARTIAL_SAT_GAIN3_1
        TNC_DIP_COLOR_PARTIAL_SAT_GAIN3_1;                      /* 0x00000DD8 */
    REG_R_TNC_DIP_COLOR_PARTIAL_SAT_GAIN3_2
        TNC_DIP_COLOR_PARTIAL_SAT_GAIN3_2;                      /* 0x00000DDC */
    REG_R_TNC_DIP_COLOR_PARTIAL_SAT_GAIN3_3
        TNC_DIP_COLOR_PARTIAL_SAT_GAIN3_3;                      /* 0x00000DE0 */
    REG_R_TNC_DIP_COLOR_PARTIAL_SAT_GAIN3_4
        TNC_DIP_COLOR_PARTIAL_SAT_GAIN3_4;                      /* 0x00000DE4 */
    REG_R_TNC_DIP_COLOR_PARTIAL_SAT_POINT1_0
        TNC_DIP_COLOR_PARTIAL_SAT_POINT1_0;                     /* 0x00000DE8 */
    REG_R_TNC_DIP_COLOR_PARTIAL_SAT_POINT1_1
        TNC_DIP_COLOR_PARTIAL_SAT_POINT1_1;                     /* 0x00000DEC */
    REG_R_TNC_DIP_COLOR_PARTIAL_SAT_POINT1_2
        TNC_DIP_COLOR_PARTIAL_SAT_POINT1_2;                     /* 0x00000DF0 */
    REG_R_TNC_DIP_COLOR_PARTIAL_SAT_POINT1_3
        TNC_DIP_COLOR_PARTIAL_SAT_POINT1_3;                     /* 0x00000DF4 */
    REG_R_TNC_DIP_COLOR_PARTIAL_SAT_POINT1_4
        TNC_DIP_COLOR_PARTIAL_SAT_POINT1_4;                     /* 0x00000DF8 */
    REG_R_TNC_DIP_COLOR_PARTIAL_SAT_POINT2_0
        TNC_DIP_COLOR_PARTIAL_SAT_POINT2_0;                     /* 0x00000DFC */
    REG_R_TNC_DIP_COLOR_PARTIAL_SAT_POINT2_1
        TNC_DIP_COLOR_PARTIAL_SAT_POINT2_1;                     /* 0x00000E00 */
    REG_R_TNC_DIP_COLOR_PARTIAL_SAT_POINT2_2
        TNC_DIP_COLOR_PARTIAL_SAT_POINT2_2;                     /* 0x00000E04 */
    REG_R_TNC_DIP_COLOR_PARTIAL_SAT_POINT2_3
        TNC_DIP_COLOR_PARTIAL_SAT_POINT2_3;                     /* 0x00000E08 */
    REG_R_TNC_DIP_COLOR_PARTIAL_SAT_POINT2_4
        TNC_DIP_COLOR_PARTIAL_SAT_POINT2_4;                     /* 0x00000E0C */
    REG_R_TNC_DIP_COLOR_START
        TNC_DIP_COLOR_START;                                    /* 0x00000E10 */
    REG_R_TNC_DIP_COLOR_INTEN
        TNC_DIP_COLOR_INTEN;                                    /* 0x00000E14 */
    REG_R_TNC_DIP_COLOR_INTSTA
        TNC_DIP_COLOR_INTSTA;                                   /* 0x00000E18 */
    REG_R_TNC_DIP_COLOR_OUT_SEL
        TNC_DIP_COLOR_OUT_SEL;                                  /* 0x00000E1C */
    REG_R_TNC_DIP_COLOR_FRAME_DONE_DEL
        TNC_DIP_COLOR_FRAME_DONE_DEL;                           /* 0x00000E20 */
    REG_R_TNC_DIP_COLOR_CRC
        TNC_DIP_COLOR_CRC;                                      /* 0x00000E24 */
    REG_R_TNC_DIP_COLOR_SW_SCRATCH
        TNC_DIP_COLOR_SW_SCRATCH;                               /* 0x00000E28 */
    REG_R_TNC_DIP_COLOR_CK_ON
        TNC_DIP_COLOR_CK_ON;                                    /* 0x00000E2C */
    REG_R_TNC_DIP_COLOR_INTERNAL_IP_WIDTH
        TNC_DIP_COLOR_INTERNAL_IP_WIDTH;                        /* 0x00000E30 */
    REG_R_TNC_DIP_COLOR_INTERNAL_IP_HEIGHT
        TNC_DIP_COLOR_INTERNAL_IP_HEIGHT;                       /* 0x00000E34 */
    REG_R_TNC_DIP_COLOR_CM1_EN
        TNC_DIP_COLOR_CM1_EN;                                   /* 0x00000E38 */
    REG_R_TNC_DIP_COLOR_CM2_EN
        TNC_DIP_COLOR_CM2_EN;                                   /* 0x00000E3C */
    REG_R_TNC_DIP_COLOR_SHADOW_CTRL
        TNC_DIP_COLOR_SHADOW_CTRL;                              /* 0x00000E40 */
    REG_R_TNC_DIP_COLOR_R0_CRC
        TNC_DIP_COLOR_R0_CRC;                                   /* 0x00000E44 */
    REG_R_TNC_DIP_COLOR_S_GAIN_BY_Y0_0
        TNC_DIP_COLOR_S_GAIN_BY_Y0_0;                           /* 0x00000E48 */
    REG_R_TNC_DIP_COLOR_S_GAIN_BY_Y0_1
        TNC_DIP_COLOR_S_GAIN_BY_Y0_1;                           /* 0x00000E4C */
    REG_R_TNC_DIP_COLOR_S_GAIN_BY_Y0_2
        TNC_DIP_COLOR_S_GAIN_BY_Y0_2;                           /* 0x00000E50 */
    REG_R_TNC_DIP_COLOR_S_GAIN_BY_Y0_3
        TNC_DIP_COLOR_S_GAIN_BY_Y0_3;                           /* 0x00000E54 */
    REG_R_TNC_DIP_COLOR_S_GAIN_BY_Y0_4
        TNC_DIP_COLOR_S_GAIN_BY_Y0_4;                           /* 0x00000E58 */
    REG_R_TNC_DIP_COLOR_S_GAIN_BY_Y64_0
        TNC_DIP_COLOR_S_GAIN_BY_Y64_0;                          /* 0x00000E5C */
    REG_R_TNC_DIP_COLOR_S_GAIN_BY_Y64_1
        TNC_DIP_COLOR_S_GAIN_BY_Y64_1;                          /* 0x00000E60 */
    REG_R_TNC_DIP_COLOR_S_GAIN_BY_Y64_2
        TNC_DIP_COLOR_S_GAIN_BY_Y64_2;                          /* 0x00000E64 */
    REG_R_TNC_DIP_COLOR_S_GAIN_BY_Y64_3
        TNC_DIP_COLOR_S_GAIN_BY_Y64_3;                          /* 0x00000E68 */
    REG_R_TNC_DIP_COLOR_S_GAIN_BY_Y64_4
        TNC_DIP_COLOR_S_GAIN_BY_Y64_4;                          /* 0x00000E6C */
    REG_R_TNC_DIP_COLOR_S_GAIN_BY_Y128_0
        TNC_DIP_COLOR_S_GAIN_BY_Y128_0;                         /* 0x00000E70 */
    REG_R_TNC_DIP_COLOR_S_GAIN_BY_Y128_1
        TNC_DIP_COLOR_S_GAIN_BY_Y128_1;                         /* 0x00000E74 */
    REG_R_TNC_DIP_COLOR_S_GAIN_BY_Y128_2
        TNC_DIP_COLOR_S_GAIN_BY_Y128_2;                         /* 0x00000E78 */
    REG_R_TNC_DIP_COLOR_S_GAIN_BY_Y128_3
        TNC_DIP_COLOR_S_GAIN_BY_Y128_3;                         /* 0x00000E7C */
    REG_R_TNC_DIP_COLOR_S_GAIN_BY_Y128_4
        TNC_DIP_COLOR_S_GAIN_BY_Y128_4;                         /* 0x00000E80 */
    REG_R_TNC_DIP_COLOR_S_GAIN_BY_Y192_0
        TNC_DIP_COLOR_S_GAIN_BY_Y192_0;                         /* 0x00000E84 */
    REG_R_TNC_DIP_COLOR_S_GAIN_BY_Y192_1
        TNC_DIP_COLOR_S_GAIN_BY_Y192_1;                         /* 0x00000E88 */
    REG_R_TNC_DIP_COLOR_S_GAIN_BY_Y192_2
        TNC_DIP_COLOR_S_GAIN_BY_Y192_2;                         /* 0x00000E8C */
    REG_R_TNC_DIP_COLOR_S_GAIN_BY_Y192_3
        TNC_DIP_COLOR_S_GAIN_BY_Y192_3;                         /* 0x00000E90 */
    REG_R_TNC_DIP_COLOR_S_GAIN_BY_Y192_4
        TNC_DIP_COLOR_S_GAIN_BY_Y192_4;                         /* 0x00000E94 */
    REG_R_TNC_DIP_COLOR_S_GAIN_BY_Y256_0
        TNC_DIP_COLOR_S_GAIN_BY_Y256_0;                         /* 0x00000E98 */
    REG_R_TNC_DIP_COLOR_S_GAIN_BY_Y256_1
        TNC_DIP_COLOR_S_GAIN_BY_Y256_1;                         /* 0x00000E9C */
    REG_R_TNC_DIP_COLOR_S_GAIN_BY_Y256_2
        TNC_DIP_COLOR_S_GAIN_BY_Y256_2;                         /* 0x00000EA0 */
    REG_R_TNC_DIP_COLOR_S_GAIN_BY_Y256_3
        TNC_DIP_COLOR_S_GAIN_BY_Y256_3;                         /* 0x00000EA4 */
    REG_R_TNC_DIP_COLOR_S_GAIN_BY_Y256_4
        TNC_DIP_COLOR_S_GAIN_BY_Y256_4;                         /* 0x00000EA8 */
    REG_R_TNC_DIP_COLOR_LSP_1
        TNC_DIP_COLOR_LSP_1;                                    /* 0x00000EAC */
    REG_R_TNC_DIP_COLOR_LSP_2
        TNC_DIP_COLOR_LSP_2;                                    /* 0x00000EB0 */
    REG_R_TNC_DIP_COLOR_CM_CONTROL
        TNC_DIP_COLOR_CM_CONTROL;                               /* 0x00000EB4 */
    REG_R_TNC_DIP_COLOR_CM_W1_HUE_0
        TNC_DIP_COLOR_CM_W1_HUE_0;                              /* 0x00000EB8 */
    REG_R_TNC_DIP_COLOR_CM_W1_HUE_1
        TNC_DIP_COLOR_CM_W1_HUE_1;                              /* 0x00000EBC */
    REG_R_TNC_DIP_COLOR_CM_W1_HUE_2
        TNC_DIP_COLOR_CM_W1_HUE_2;                              /* 0x00000EC0 */
    REG_R_TNC_DIP_COLOR_CM_W1_HUE_3
        TNC_DIP_COLOR_CM_W1_HUE_3;                              /* 0x00000EC4 */
    REG_R_TNC_DIP_COLOR_CM_W1_HUE_4
        TNC_DIP_COLOR_CM_W1_HUE_4;                              /* 0x00000EC8 */
    REG_R_TNC_DIP_COLOR_CM_W1_LUMA_0
        TNC_DIP_COLOR_CM_W1_LUMA_0;                             /* 0x00000ECC */
    REG_R_TNC_DIP_COLOR_CM_W1_LUMA_1
        TNC_DIP_COLOR_CM_W1_LUMA_1;                             /* 0x00000ED0 */
    REG_R_TNC_DIP_COLOR_CM_W1_LUMA_2
        TNC_DIP_COLOR_CM_W1_LUMA_2;                             /* 0x00000ED4 */
    REG_R_TNC_DIP_COLOR_CM_W1_LUMA_3
        TNC_DIP_COLOR_CM_W1_LUMA_3;                             /* 0x00000ED8 */
    REG_R_TNC_DIP_COLOR_CM_W1_LUMA_4
        TNC_DIP_COLOR_CM_W1_LUMA_4;                             /* 0x00000EDC */
    REG_R_TNC_DIP_COLOR_CM_W1_SAT_0
        TNC_DIP_COLOR_CM_W1_SAT_0;                              /* 0x00000EE0 */
    REG_R_TNC_DIP_COLOR_CM_W1_SAT_1
        TNC_DIP_COLOR_CM_W1_SAT_1;                              /* 0x00000EE4 */
    REG_R_TNC_DIP_COLOR_CM_W1_SAT_2
        TNC_DIP_COLOR_CM_W1_SAT_2;                              /* 0x00000EE8 */
    REG_R_TNC_DIP_COLOR_CM_W1_SAT_3
        TNC_DIP_COLOR_CM_W1_SAT_3;                              /* 0x00000EEC */
    REG_R_TNC_DIP_COLOR_CM_W1_SAT_4
        TNC_DIP_COLOR_CM_W1_SAT_4;                              /* 0x00000EF0 */
    REG_R_TNC_DIP_COLOR_CM_W2_HUE_0
        TNC_DIP_COLOR_CM_W2_HUE_0;                              /* 0x00000EF4 */
    REG_R_TNC_DIP_COLOR_CM_W2_HUE_1
        TNC_DIP_COLOR_CM_W2_HUE_1;                              /* 0x00000EF8 */
    REG_R_TNC_DIP_COLOR_CM_W2_HUE_2
        TNC_DIP_COLOR_CM_W2_HUE_2;                              /* 0x00000EFC */
    REG_R_TNC_DIP_COLOR_CM_W2_HUE_3
        TNC_DIP_COLOR_CM_W2_HUE_3;                              /* 0x00000F00 */
    REG_R_TNC_DIP_COLOR_CM_W2_HUE_4
        TNC_DIP_COLOR_CM_W2_HUE_4;                              /* 0x00000F04 */
    REG_R_TNC_DIP_COLOR_CM_W2_LUMA_0
        TNC_DIP_COLOR_CM_W2_LUMA_0;                             /* 0x00000F08 */
    REG_R_TNC_DIP_COLOR_CM_W2_LUMA_1
        TNC_DIP_COLOR_CM_W2_LUMA_1;                             /* 0x00000F0C */
    REG_R_TNC_DIP_COLOR_CM_W2_LUMA_2
        TNC_DIP_COLOR_CM_W2_LUMA_2;                             /* 0x00000F10 */
    REG_R_TNC_DIP_COLOR_CM_W2_LUMA_3
        TNC_DIP_COLOR_CM_W2_LUMA_3;                             /* 0x00000F14 */
    REG_R_TNC_DIP_COLOR_CM_W2_LUMA_4
        TNC_DIP_COLOR_CM_W2_LUMA_4;                             /* 0x00000F18 */
    REG_R_TNC_DIP_COLOR_CM_W2_SAT_0
        TNC_DIP_COLOR_CM_W2_SAT_0;                              /* 0x00000F1C */
    REG_R_TNC_DIP_COLOR_CM_W2_SAT_1
        TNC_DIP_COLOR_CM_W2_SAT_1;                              /* 0x00000F20 */
    REG_R_TNC_DIP_COLOR_CM_W2_SAT_2
        TNC_DIP_COLOR_CM_W2_SAT_2;                              /* 0x00000F24 */
    REG_R_TNC_DIP_COLOR_CM_W2_SAT_3
        TNC_DIP_COLOR_CM_W2_SAT_3;                              /* 0x00000F28 */
    REG_R_TNC_DIP_COLOR_CM_W2_SAT_4
        TNC_DIP_COLOR_CM_W2_SAT_4;                              /* 0x00000F2C */
    REG_R_TNC_DIP_COLOR_CM_W3_HUE_0
        TNC_DIP_COLOR_CM_W3_HUE_0;                              /* 0x00000F30 */
    REG_R_TNC_DIP_COLOR_CM_W3_HUE_1
        TNC_DIP_COLOR_CM_W3_HUE_1;                              /* 0x00000F34 */
    REG_R_TNC_DIP_COLOR_CM_W3_HUE_2
        TNC_DIP_COLOR_CM_W3_HUE_2;                              /* 0x00000F38 */
    REG_R_TNC_DIP_COLOR_CM_W3_HUE_3
        TNC_DIP_COLOR_CM_W3_HUE_3;                              /* 0x00000F3C */
    REG_R_TNC_DIP_COLOR_CM_W3_HUE_4
        TNC_DIP_COLOR_CM_W3_HUE_4;                              /* 0x00000F40 */
    REG_R_TNC_DIP_COLOR_CM_W3_LUMA_0
        TNC_DIP_COLOR_CM_W3_LUMA_0;                             /* 0x00000F44 */
    REG_R_TNC_DIP_COLOR_CM_W3_LUMA_1
        TNC_DIP_COLOR_CM_W3_LUMA_1;                             /* 0x00000F48 */
    REG_R_TNC_DIP_COLOR_CM_W3_LUMA_2
        TNC_DIP_COLOR_CM_W3_LUMA_2;                             /* 0x00000F4C */
    REG_R_TNC_DIP_COLOR_CM_W3_LUMA_3
        TNC_DIP_COLOR_CM_W3_LUMA_3;                             /* 0x00000F50 */
    REG_R_TNC_DIP_COLOR_CM_W3_LUMA_4
        TNC_DIP_COLOR_CM_W3_LUMA_4;                             /* 0x00000F54 */
    REG_R_TNC_DIP_COLOR_CM_W3_SAT_0
        TNC_DIP_COLOR_CM_W3_SAT_0;                              /* 0x00000F58 */
    REG_R_TNC_DIP_COLOR_CM_W3_SAT_1
        TNC_DIP_COLOR_CM_W3_SAT_1;                              /* 0x00000F5C */
    REG_R_TNC_DIP_COLOR_CM_W3_SAT_2
        TNC_DIP_COLOR_CM_W3_SAT_2;                              /* 0x00000F60 */
    REG_R_TNC_DIP_COLOR_CM_W3_SAT_3
        TNC_DIP_COLOR_CM_W3_SAT_3;                              /* 0x00000F64 */
    REG_R_TNC_DIP_COLOR_CM_W3_SAT_4
        TNC_DIP_COLOR_CM_W3_SAT_4;                              /* 0x00000F68 */
    UINT32
        rsv_5F6C[37];                                 /* 0x00000F6C..00000FFF */
    REG_R_TNC_DEBUG_REG
        TNC_DEBUG_REG;                                          /* 0x00001000 */
    REG_R_TNC_C2G_CONV_0A
        TNC_C2G_CONV_0A;                                        /* 0x00001004 */
    REG_R_TNC_C2G_CONV_0B
        TNC_C2G_CONV_0B;                                        /* 0x00001008 */
    REG_R_TNC_C2G_CONV_1A
        TNC_C2G_CONV_1A;                                        /* 0x0000100C */
    REG_R_TNC_C2G_CONV_1B
        TNC_C2G_CONV_1B;                                        /* 0x00001010 */
    REG_R_TNC_C2G_CONV_2A
        TNC_C2G_CONV_2A;                                        /* 0x00001014 */
    REG_R_TNC_C2G_CONV_2B
        TNC_C2G_CONV_2B;                                        /* 0x00001018 */
    REG_R_TNC_G2C_CONV_0A
        TNC_G2C_CONV_0A;                                        /* 0x0000101C */
    REG_R_TNC_G2C_CONV_0B
        TNC_G2C_CONV_0B;                                        /* 0x00001020 */
    REG_R_TNC_G2C_CONV_1A
        TNC_G2C_CONV_1A;                                        /* 0x00001024 */
    REG_R_TNC_G2C_CONV_1B
        TNC_G2C_CONV_1B;                                        /* 0x00001028 */
    REG_R_TNC_G2C_CONV_2A
        TNC_G2C_CONV_2A;                                        /* 0x0000102C */
    REG_R_TNC_G2C_CONV_2B
        TNC_G2C_CONV_2B;                                        /* 0x00001030 */
    REG_R_TNC_CURVE_GGM_LUT
        TNC_CURVE_GGM_LUT[256];                       /* 0x00001034..00001430 */
    REG_R_TNC_CURVE_GGM_CTRL
        TNC_CURVE_GGM_CTRL;                                     /* 0x00001434 */
    REG_R_TNC_HFE_V_RNG_A
        TNC_HFE_V_RNG_A;                                        /* 0x00001438 */
    REG_R_TNC_HFE_V_RNG_B
        TNC_HFE_V_RNG_B;                                        /* 0x0000143C */
    REG_R_TNC_HFE_H_RNG_A
        TNC_HFE_H_RNG_A;                                        /* 0x00001440 */
    REG_R_TNC_HFE_H_RNG_B
        TNC_HFE_H_RNG_B;                                        /* 0x00001444 */
    REG_R_TNC_HFE_Y_CPX
        TNC_HFE_Y_CPX;                                          /* 0x00001448 */
    REG_R_TNC_HFE_Y_CPY
        TNC_HFE_Y_CPY;                                          /* 0x0000144C */
    REG_R_TNC_HFE_Y_SP
        TNC_HFE_Y_SP;                                           /* 0x00001450 */
    REG_R_TNC_HFE_BLD_CPY
        TNC_HFE_BLD_CPY;                                        /* 0x00001454 */
    REG_R_TNC_HFE_BLD_SP
        TNC_HFE_BLD_SP;                                         /* 0x00001458 */
    REG_R_TNC_HFE_PARA
        TNC_HFE_PARA;                                           /* 0x0000145C */
    REG_R_TNC_HFR_PARA
        TNC_HFR_PARA;                                           /* 0x00001460 */
    REG_R_TNC_BCE_FORMAT
        TNC_BCE_FORMAT;                                         /* 0x00001464 */
    REG_R_TNC_BCE_BLK_NUM
        TNC_BCE_BLK_NUM;                                        /* 0x00001468 */
    REG_R_TNC_BCE_BLK_ALPHA
        TNC_BCE_BLK_ALPHA;                                      /* 0x0000146C */
    REG_R_TNC_BCE_BLK_SIZE
        TNC_BCE_BLK_SIZE;                                       /* 0x00001470 */
    REG_R_TNC_BCE_CURVE_LUT
        TNC_BCE_CURVE_LUT[648];                       /* 0x00001474..00001E90 */
    REG_R_TNC_GTM_FORMAT
        TNC_GTM_FORMAT;                                         /* 0x00001E94 */
    REG_R_TNC_GTM_LFTC_Y00
        TNC_GTM_LFTC_Y00;                                       /* 0x00001E98 */
    REG_R_TNC_GTM_LFTC_Y02
        TNC_GTM_LFTC_Y02;                                       /* 0x00001E9C */
    REG_R_TNC_GTM_LFTC_Y04
        TNC_GTM_LFTC_Y04;                                       /* 0x00001EA0 */
    REG_R_TNC_GTM_LFTC_Y06
        TNC_GTM_LFTC_Y06;                                       /* 0x00001EA4 */
    REG_R_TNC_GTM_LFTC_Y08
        TNC_GTM_LFTC_Y08;                                       /* 0x00001EA8 */
    REG_R_TNC_GTM_LFTC_Y10
        TNC_GTM_LFTC_Y10;                                       /* 0x00001EAC */
    REG_R_TNC_GTM_LFTC_Y12
        TNC_GTM_LFTC_Y12;                                       /* 0x00001EB0 */
    REG_R_TNC_GTM_LFTC_Y14
        TNC_GTM_LFTC_Y14;                                       /* 0x00001EB4 */
    REG_R_TNC_GTM_LFTC_Y16
        TNC_GTM_LFTC_Y16;                                       /* 0x00001EB8 */
    REG_R_TNC_LME_V_RNG
        TNC_LME_V_RNG;                                          /* 0x00001EBC */
    REG_R_TNC_LME_H_RNG
        TNC_LME_H_RNG;                                          /* 0x00001EC0 */
    REG_R_TNC_LME_V_CPX
        TNC_LME_V_CPX;                                          /* 0x00001EC4 */
    REG_R_TNC_LME_DBLD_CPY
        TNC_LME_DBLD_CPY;                                       /* 0x00001EC8 */
    REG_R_TNC_LME_DBLD_SP
        TNC_LME_DBLD_SP;                                        /* 0x00001ECC */
    REG_R_TNC_LME_PARA
        TNC_LME_PARA;                                           /* 0x00001ED0 */
    REG_R_TNC_TILE_BLK_NUM
        TNC_TILE_BLK_NUM;                                       /* 0x00001ED4 */
    REG_R_TNC_TILE_BLK_X_CNT
        TNC_TILE_BLK_X_CNT;                                     /* 0x00001ED8 */
    REG_R_TNC_TILE_BLK_Y_CNT
        TNC_TILE_BLK_Y_CNT;                                     /* 0x00001EDC */
    REG_R_TNC_TILE_SIZE
        TNC_TILE_SIZE;                                          /* 0x00001EE0 */
    REG_R_TNC_TILE_CTL
        TNC_TILE_CTL;                                           /* 0x00001EE4 */
    REG_R_TNC_MODULE_EN
        TNC_MODULE_EN;                                          /* 0x00001EE8 */
    REG_R_TNC_MOD_DCM_DIS
        TNC_MOD_DCM_DIS;                                        /* 0x00001EEC */
    REG_R_TNC_MOD_DCM_STATUS
        TNC_MOD_DCM_STATUS;                                     /* 0x00001EF0 */
    REG_R_TNC_MOD2_DCM_STATUS
        TNC_MOD2_DCM_STATUS;                                    /* 0x00001EF4 */
    REG_R_TNC_MOD_REQ_STATUS
        TNC_MOD_REQ_STATUS;                                     /* 0x00001EF8 */
    REG_R_TNC_MOD2_REQ_STATUS
        TNC_MOD2_REQ_STATUS;                                    /* 0x00001EFC */
    REG_R_TNC_MOD_RDY_STATUS
        TNC_MOD_RDY_STATUS;                                     /* 0x00001F00 */
    REG_R_TNC_MOD2_RDY_STATUS
        TNC_MOD2_RDY_STATUS;                                    /* 0x00001F04 */
    REG_R_TNC_DEBUG_SET
        TNC_DEBUG_SET;                                          /* 0x00001F08 */
    REG_R_TNC_TNC_CTL
        TNC_TNC_CTL;                                            /* 0x00001F0C */
    UINT32
        rsv_6F10[60];                                 /* 0x00001F10..00001FFF */
    REG_R_TNC_TGGM_LUT
        TNC_TGGM_LUT[256];                            /* 0x00002000..000023FC */
    REG_R_TNC_TGGM_CTRL
        TNC_TGGM_CTRL;                                          /* 0x00002400 */
    REG_R_TNC_TIGGM_LUT
        TNC_TIGGM_LUT[256];                           /* 0x00002404..00002800 */
    REG_R_TNC_TIGGM_CTRL
        TNC_TIGGM_CTRL;                                         /* 0x00002804 */
};

/**
 * Mediatek camera tnr tuning setting
 * All the member of this structure are confidential
 */
struct mtk_img_uapi_regmap_raw_tnr {
    REG_R_TNR_TOP_CTRL
        TNR_TOP_CTRL;                                           /* 0x00000000 */
    REG_R_TNR_TOP_CTRL2
        TNR_TOP_CTRL2;                                          /* 0x00000004 */
    UINT32
        rsv_3008;                                               /* 0x00000008 */
    REG_R_TNR_TOP_RST
        TNR_TOP_RST;                                            /* 0x0000000C */
    REG_R_TNR_SIZE
        TNR_SIZE;                                               /* 0x00000010 */
    REG_R_TNR_ATPG
        TNR_ATPG;                                               /* 0x00000014 */
    REG_R_TNR_MULTISCALE_ROLLING
        TNR_MULTISCALE_ROLLING;                                 /* 0x00000018 */
    REG_R_TNR_MULTISCALE_ROLLING2
        TNR_MULTISCALE_ROLLING2;                                /* 0x0000001C */
    REG_R_TNR_TNR_STR_Y
        TNR_TNR_STR_Y;                                          /* 0x00000020 */
    REG_R_TNR_TNR_STR_UV
        TNR_TNR_STR_UV;                                         /* 0x00000024 */
    REG_R_TNR_FREQUENCY_DIFFERENCE
        TNR_FREQUENCY_DIFFERENCE;                               /* 0x00000028 */
    REG_R_TNR_FREQUENCY_NES
        TNR_FREQUENCY_NES;                                      /* 0x0000002C */
    REG_R_TNR_FREQUENCY_BANDPASS_FILTER0
        TNR_FREQUENCY_BANDPASS_FILTER0;                         /* 0x00000030 */
    REG_R_TNR_FREQUENCY_BANDPASS_FILTER1
        TNR_FREQUENCY_BANDPASS_FILTER1;                         /* 0x00000034 */
    REG_R_TNR_GRADIENT_DIFFERENCE0
        TNR_GRADIENT_DIFFERENCE0;                               /* 0x00000038 */
    REG_R_TNR_GRADIENT_DIFFERENCE1
        TNR_GRADIENT_DIFFERENCE1;                               /* 0x0000003C */
    REG_R_TNR_GRADIENT_NES
        TNR_GRADIENT_NES;                                       /* 0x00000040 */
    REG_R_TNR_MEAN_SMOOTH_THD0
        TNR_MEAN_SMOOTH_THD0;                                   /* 0x00000044 */
    REG_R_TNR_MEAN_SMOOTH_THD1
        TNR_MEAN_SMOOTH_THD1;                                   /* 0x00000048 */
    REG_R_TNR_MEAN_SMOOTH_WGT0
        TNR_MEAN_SMOOTH_WGT0;                                   /* 0x0000004C */
    REG_R_TNR_MEAN_SMOOTH_SLP0
        TNR_MEAN_SMOOTH_SLP0;                                   /* 0x00000050 */
    REG_R_TNR_MEAN_DIFFERENCE0
        TNR_MEAN_DIFFERENCE0;                                   /* 0x00000054 */
    REG_R_TNR_MEAN_DIFFERENCE1
        TNR_MEAN_DIFFERENCE1;                                   /* 0x00000058 */
    REG_R_TNR_MEAN_DIFFERENCE2
        TNR_MEAN_DIFFERENCE2;                                   /* 0x0000005C */
    REG_R_TNR_MEAN_NES
        TNR_MEAN_NES;                                           /* 0x00000060 */
    REG_R_TNR_GRADIENT_SMOOTH_THD0
        TNR_GRADIENT_SMOOTH_THD0;                               /* 0x00000064 */
    REG_R_TNR_GRADIENT_SMOOTH_THD1
        TNR_GRADIENT_SMOOTH_THD1;                               /* 0x00000068 */
    REG_R_TNR_GRADIENT_SMOOTH_WGT0
        TNR_GRADIENT_SMOOTH_WGT0;                               /* 0x0000006C */
    REG_R_TNR_GRADIENT_SMOOTH_SLP0
        TNR_GRADIENT_SMOOTH_SLP0;                               /* 0x00000070 */
    REG_R_TNR_RESIDUE_DIFFERENCE0
        TNR_RESIDUE_DIFFERENCE0;                                /* 0x00000074 */
    REG_R_TNR_RESIDUE_DIFFERENCE1
        TNR_RESIDUE_DIFFERENCE1;                                /* 0x00000078 */
    REG_R_TNR_RESI_Y_SMOOTH_THD0
        TNR_RESI_Y_SMOOTH_THD0;                                 /* 0x0000007C */
    REG_R_TNR_RESI_Y_SMOOTH_THD1
        TNR_RESI_Y_SMOOTH_THD1;                                 /* 0x00000080 */
    REG_R_TNR_RESI_Y_SMOOTH_WGT0
        TNR_RESI_Y_SMOOTH_WGT0;                                 /* 0x00000084 */
    REG_R_TNR_RESI_Y_SMOOTH_SLP0
        TNR_RESI_Y_SMOOTH_SLP0;                                 /* 0x00000088 */
    REG_R_TNR_RESI_UV_SMOOTH_THD0
        TNR_RESI_UV_SMOOTH_THD0;                                /* 0x0000008C */
    REG_R_TNR_RESI_UV_SMOOTH_THD1
        TNR_RESI_UV_SMOOTH_THD1;                                /* 0x00000090 */
    REG_R_TNR_RESI_UV_SMOOTH_WGT0
        TNR_RESI_UV_SMOOTH_WGT0;                                /* 0x00000094 */
    REG_R_TNR_RESI_UV_SMOOTH_SLP0
        TNR_RESI_UV_SMOOTH_SLP0;                                /* 0x00000098 */
    REG_R_TNR_GLOBAL_FREQUENCY_ANALYSIS0
        TNR_GLOBAL_FREQUENCY_ANALYSIS0;                         /* 0x0000009C */
    REG_R_TNR_GLOBAL_FREQUENCY_ANALYSIS1
        TNR_GLOBAL_FREQUENCY_ANALYSIS1;                         /* 0x000000A0 */
    REG_R_TNR_GLOBAL_FREQUENCY_ANALYSIS2
        TNR_GLOBAL_FREQUENCY_ANALYSIS2;                         /* 0x000000A4 */
    REG_R_TNR_GLOBAL_FREQUENCY_ANALYSIS3
        TNR_GLOBAL_FREQUENCY_ANALYSIS3;                         /* 0x000000A8 */
    REG_R_TNR_GLOBAL_FREQUENCY_COEFFICIENT0
        TNR_GLOBAL_FREQUENCY_COEFFICIENT0;                      /* 0x000000AC */
    REG_R_TNR_GLOBAL_FREQUENCY_COEFFICIENT1
        TNR_GLOBAL_FREQUENCY_COEFFICIENT1;                      /* 0x000000B0 */
    REG_R_TNR_GLOBAL_FREQUENCY_COEFFICIENT2
        TNR_GLOBAL_FREQUENCY_COEFFICIENT2;                      /* 0x000000B4 */
    REG_R_TNR_GLOBAL_FREQUENCY_COEFFICIENT3
        TNR_GLOBAL_FREQUENCY_COEFFICIENT3;                      /* 0x000000B8 */
    REG_R_TNR_GLOBAL_FREQUENCY_COEFFICIENT4
        TNR_GLOBAL_FREQUENCY_COEFFICIENT4;                      /* 0x000000BC */
    REG_R_TNR_GLOBAL_FREQUENCY_COEFFICIENT5
        TNR_GLOBAL_FREQUENCY_COEFFICIENT5;                      /* 0x000000C0 */
    REG_R_TNR_GLOBAL_FREQUENCY_STATISTICS0
        TNR_GLOBAL_FREQUENCY_STATISTICS0;                       /* 0x000000C4 */
    UINT32
        rsv_30C8;                                               /* 0x000000C8 */
    REG_R_TNR_EDGE_CONFIDENCE0
        TNR_EDGE_CONFIDENCE0;                                   /* 0x000000CC */
    REG_R_TNR_EDGE_CONFIDENCE1
        TNR_EDGE_CONFIDENCE1;                                   /* 0x000000D0 */
    REG_R_TNR_EDGE_CONFIDENCE2
        TNR_EDGE_CONFIDENCE2;                                   /* 0x000000D4 */
    REG_R_TNR_BLENDING_CONTROL0
        TNR_BLENDING_CONTROL0;                                  /* 0x000000D8 */
    REG_R_TNR_BLENDING_CONTROL1
        TNR_BLENDING_CONTROL1;                                  /* 0x000000DC */
    REG_R_TNR_BLENDING_CONTROL2
        TNR_BLENDING_CONTROL2;                                  /* 0x000000E0 */
    REG_R_TNR_BLENDING_CONTROL3
        TNR_BLENDING_CONTROL3;                                  /* 0x000000E4 */
    REG_R_TNR_BLENDING_CONTROL4
        TNR_BLENDING_CONTROL4;                                  /* 0x000000E8 */
    REG_R_TNR_BLENDING_CONTROL5
        TNR_BLENDING_CONTROL5;                                  /* 0x000000EC */
    REG_R_TNR_BLENDING_CONTROL6
        TNR_BLENDING_CONTROL6;                                  /* 0x000000F0 */
    REG_R_TNR_BLENDING_CONTROL7
        TNR_BLENDING_CONTROL7;                                  /* 0x000000F4 */
    REG_R_TNR_CONFIDENCE_ACCUMULATION
        TNR_CONFIDENCE_ACCUMULATION;                            /* 0x000000F8 */
    REG_R_TNR_AGGRESSIVE_BLENDING0
        TNR_AGGRESSIVE_BLENDING0;                               /* 0x000000FC */
    REG_R_TNR_AGGRESSIVE_BLENDING1
        TNR_AGGRESSIVE_BLENDING1;                               /* 0x00000100 */
    REG_R_TNR_LUMINANCE_CONTROL0
        TNR_LUMINANCE_CONTROL0;                                 /* 0x00000104 */
    REG_R_TNR_LUMINANCE_CONTROL1
        TNR_LUMINANCE_CONTROL1;                                 /* 0x00000108 */
    REG_R_TNR_LUMINANCE_CONTROL2
        TNR_LUMINANCE_CONTROL2;                                 /* 0x0000010C */
    REG_R_TNR_LUMINANCE_CONTROL3
        TNR_LUMINANCE_CONTROL3;                                 /* 0x00000110 */
    REG_R_TNR_SHADING_LINK0
        TNR_SHADING_LINK0;                                      /* 0x00000114 */
    REG_R_TNR_SHADING_LINK1
        TNR_SHADING_LINK1;                                      /* 0x00000118 */
    REG_R_TNR_NOISE_LEVEL_STATISTICS0
        TNR_NOISE_LEVEL_STATISTICS0;                            /* 0x0000011C */
    REG_R_TNR_NOISE_LEVEL_STATISTICS1
        TNR_NOISE_LEVEL_STATISTICS1;                            /* 0x00000120 */
    REG_R_TNR_TILE_STATISTICS0
        TNR_TILE_STATISTICS0;                                   /* 0x00000124 */
    REG_R_TNR_TILE_STATISTICS1
        TNR_TILE_STATISTICS1;                                   /* 0x00000128 */
    REG_R_TNR_BACKGROUND_PROTECTION0
        TNR_BACKGROUND_PROTECTION0;                             /* 0x0000012C */
    REG_R_TNR_BACKGROUND_PROTECTION1
        TNR_BACKGROUND_PROTECTION1;                             /* 0x00000130 */
    REG_R_TNR_VALID_BIT_ADJUSTMENT
        TNR_VALID_BIT_ADJUSTMENT;                               /* 0x00000134 */
    REG_R_TNR_NON_LOCAL_MEANS_FILTERING0
        TNR_NON_LOCAL_MEANS_FILTERING0;                         /* 0x00000138 */
    REG_R_TNR_NON_LOCAL_MEANS_FILTERING1
        TNR_NON_LOCAL_MEANS_FILTERING1;                         /* 0x0000013C */
    REG_R_TNR_NON_LOCAL_MEANS_FILTERING2
        TNR_NON_LOCAL_MEANS_FILTERING2;                         /* 0x00000140 */
    REG_R_TNR_NON_LOCAL_MEANS_FILTERING3
        TNR_NON_LOCAL_MEANS_FILTERING3;                         /* 0x00000144 */
    UINT32
        rsv_3148;                                               /* 0x00000148 */
    REG_R_TNR_HIGH_FREQUENCY_ENHANCEMENT0
        TNR_HIGH_FREQUENCY_ENHANCEMENT0;                        /* 0x0000014C */
    REG_R_TNR_HIGH_FREQUENCY_ENHANCEMENT1
        TNR_HIGH_FREQUENCY_ENHANCEMENT1;                        /* 0x00000150 */
    REG_R_TNR_HIGH_FREQUENCY_ENHANCEMENT2
        TNR_HIGH_FREQUENCY_ENHANCEMENT2;                        /* 0x00000154 */
    REG_R_TNR_HFE_NES0
        TNR_HFE_NES0;                                           /* 0x00000158 */
    REG_R_TNR_HFE_NES1
        TNR_HFE_NES1;                                           /* 0x0000015C */
    UINT32
        rsv_3160;                                               /* 0x00000160 */
    REG_R_TNR_TEMPORAL
        TNR_TEMPORAL;                                           /* 0x00000164 */
    REG_R_TNR_SPATIAL
        TNR_SPATIAL;                                            /* 0x00000168 */
    UINT32
        rsv_316C[18];                                 /* 0x0000016C..000001B3 */
    REG_R_TNR_GF_REG
        TNR_GF_REG;                                             /* 0x000001B4 */
    REG_R_TNR_IN1_CNT
        TNR_IN1_CNT;                                            /* 0x000001B8 */
    REG_R_TNR_IN2_CNT
        TNR_IN2_CNT;                                            /* 0x000001BC */
    REG_R_TNR_IN3_CNT
        TNR_IN3_CNT;                                            /* 0x000001C0 */
    REG_R_TNR_IN4_CNT
        TNR_IN4_CNT;                                            /* 0x000001C4 */
    REG_R_TNR_IN5_CNT
        TNR_IN5_CNT;                                            /* 0x000001C8 */
    REG_R_TNR_IN6_CNT
        TNR_IN6_CNT;                                            /* 0x000001CC */
    REG_R_TNR_IN7_CNT
        TNR_IN7_CNT;                                            /* 0x000001D0 */
    REG_R_TNR_IN8_CNT
        TNR_IN8_CNT;                                            /* 0x000001D4 */
    REG_R_TNR_IN9_CNT
        TNR_IN9_CNT;                                            /* 0x000001D8 */
    REG_R_TNR_IN10_CNT
        TNR_IN10_CNT;                                           /* 0x000001DC */
    REG_R_TNR_IN11_CNT
        TNR_IN11_CNT;                                           /* 0x000001E0 */
    UINT32
        rsv_31E4;                                               /* 0x000001E4 */
    REG_R_TNR_OUT1_CNT
        TNR_OUT1_CNT;                                           /* 0x000001E8 */
    REG_R_TNR_OUT2_CNT
        TNR_OUT2_CNT;                                           /* 0x000001EC */
    REG_R_TNR_OUT3_CNT
        TNR_OUT3_CNT;                                           /* 0x000001F0 */
    REG_R_TNR_OUT4_CNT
        TNR_OUT4_CNT;                                           /* 0x000001F4 */
    REG_R_TNR_IN1_STATUS
        TNR_IN1_STATUS;                                         /* 0x000001F8 */
    REG_R_TNR_IN2_STATUS
        TNR_IN2_STATUS;                                         /* 0x000001FC */
    REG_R_TNR_IN3_STATUS
        TNR_IN3_STATUS;                                         /* 0x00000200 */
    REG_R_TNR_IN4_STATUS
        TNR_IN4_STATUS;                                         /* 0x00000204 */
    REG_R_TNR_IN5_STATUS
        TNR_IN5_STATUS;                                         /* 0x00000208 */
    REG_R_TNR_IN6_STATUS
        TNR_IN6_STATUS;                                         /* 0x0000020C */
    REG_R_TNR_IN7_STATUS
        TNR_IN7_STATUS;                                         /* 0x00000210 */
    REG_R_TNR_IN8_STATUS
        TNR_IN8_STATUS;                                         /* 0x00000214 */
    REG_R_TNR_IN9_STATUS
        TNR_IN9_STATUS;                                         /* 0x00000218 */
    REG_R_TNR_IN10_STATUS
        TNR_IN10_STATUS;                                        /* 0x0000021C */
    REG_R_TNR_IN11_STATUS
        TNR_IN11_STATUS;                                        /* 0x00000220 */
    UINT32
        rsv_3224;                                               /* 0x00000224 */
    REG_R_TNR_OUT1_STATUS
        TNR_OUT1_STATUS;                                        /* 0x00000228 */
    REG_R_TNR_OUT2_STATUS
        TNR_OUT2_STATUS;                                        /* 0x0000022C */
    REG_R_TNR_OUT3_STATUS
        TNR_OUT3_STATUS;                                        /* 0x00000230 */
    REG_R_TNR_OUT4_STATUS
        TNR_OUT4_STATUS;                                        /* 0x00000234 */
    UINT32
        rsv_3238[9];                                  /* 0x00000238..0000025B */
    REG_R_TNR_STAT_INIT_PHASE0
        TNR_STAT_INIT_PHASE0;                                   /* 0x0000025C */
    REG_R_TNR_STAT_INIT_PHASE1
        TNR_STAT_INIT_PHASE1;                                   /* 0x00000260 */
    UINT32
        rsv_3264[7];                                  /* 0x00000264..0000027F */
    REG_R_TNR_DUMMY0
        TNR_DUMMY0;                                             /* 0x00000280 */
    REG_R_TNR_DUMMY1
        TNR_DUMMY1;                                             /* 0x00000284 */
    REG_R_TNR_DUMMY2
        TNR_DUMMY2;                                             /* 0x00000288 */
    UINT32
        rsv_328C[5];                                  /* 0x0000028C..0000029F */
    REG_R_TNR_YCNR_FLT_CONFIG
        TNR_YCNR_FLT_CONFIG;                                    /* 0x000002A0 */
    UINT32
        rsv_32A4;                                               /* 0x000002A4 */
    REG_R_TNR_YCNR_THR_1
        TNR_YCNR_THR_1;                                         /* 0x000002A8 */
    REG_R_TNR_YCNR_CURVE_1
        TNR_YCNR_CURVE_1;                                       /* 0x000002AC */
    REG_R_TNR_YCNR_CURVE_2
        TNR_YCNR_CURVE_2;                                       /* 0x000002B0 */
    REG_R_TNR_YCNR_CURVE_3
        TNR_YCNR_CURVE_3;                                       /* 0x000002B4 */
    REG_R_TNR_YCNR_CURVE_4
        TNR_YCNR_CURVE_4;                                       /* 0x000002B8 */
    REG_R_TNR_YCNR_CURVE_5
        TNR_YCNR_CURVE_5;                                       /* 0x000002BC */
    REG_R_TNR_YCNR_CURVE_6
        TNR_YCNR_CURVE_6;                                       /* 0x000002C0 */
    REG_R_TNR_YCNR_CURVE_7
        TNR_YCNR_CURVE_7;                                       /* 0x000002C4 */
    REG_R_TNR_YCNR_CURVE_8
        TNR_YCNR_CURVE_8;                                       /* 0x000002C8 */
    REG_R_TNR_YCNR_CURVE_9
        TNR_YCNR_CURVE_9;                                       /* 0x000002CC */
    REG_R_TNR_YCNR_CURVE_10
        TNR_YCNR_CURVE_10;                                      /* 0x000002D0 */
    REG_R_TNR_YCNR_CURVE_11
        TNR_YCNR_CURVE_11;                                      /* 0x000002D4 */
    REG_R_TNR_YCNR_CURVE_12
        TNR_YCNR_CURVE_12;                                      /* 0x000002D8 */
    REG_R_TNR_YCNR_CURVE_13
        TNR_YCNR_CURVE_13;                                      /* 0x000002DC */
    REG_R_TNR_YCNR_CURVE_14
        TNR_YCNR_CURVE_14;                                      /* 0x000002E0 */
    REG_R_TNR_YCNR_CURVE_15
        TNR_YCNR_CURVE_15;                                      /* 0x000002E4 */
    REG_R_TNR_YCNR_DBG_6
        TNR_YCNR_DBG_6;                                         /* 0x000002E8 */
    REG_R_TNR_YCNR_DMY_0
        TNR_YCNR_DMY_0;                                         /* 0x000002EC */
    REG_R_TNR_YCNR_DBG_9
        TNR_YCNR_DBG_9;                                         /* 0x000002F0 */
    REG_R_TNR_YCNR_DBG_10
        TNR_YCNR_DBG_10;                                        /* 0x000002F4 */
    REG_R_TNR_YCNR_DBG_11
        TNR_YCNR_DBG_11;                                        /* 0x000002F8 */
    REG_R_TNR_YCNR_DBG_12
        TNR_YCNR_DBG_12;                                        /* 0x000002FC */
    REG_R_TNR_YCNR_DMY_1
        TNR_YCNR_DMY_1;                                         /* 0x00000300 */
    REG_R_TNR_YCNR_DMY_2
        TNR_YCNR_DMY_2;                                         /* 0x00000304 */
    REG_R_TNR_YCNR_WGT_CTRL
        TNR_YCNR_WGT_CTRL;                                      /* 0x00000308 */
    REG_R_TNR_NOISE_TABLE
        TNR_NOISE_TABLE;                                        /* 0x0000030C */
    REG_R_TNR_MVP_0
        TNR_MVP_0;                                              /* 0x00000310 */
    REG_R_TNR_MVP_1
        TNR_MVP_1;                                              /* 0x00000314 */
    REG_R_TNR_MVP_2
        TNR_MVP_2;                                              /* 0x00000318 */
    REG_R_TNR_MVP_3
        TNR_MVP_3;                                              /* 0x0000031C */
    REG_R_TNR_MEMA
        TNR_MEMA;                                               /* 0x00000320 */
    REG_R_TNR_BLENDING_PRIOR_0
        TNR_BLENDING_PRIOR_0;                                   /* 0x00000324 */
    REG_R_TNR_BLENDING_PRIOR_1
        TNR_BLENDING_PRIOR_1;                                   /* 0x00000328 */
    REG_R_TNR_EXPOSURE
        TNR_EXPOSURE;                                           /* 0x0000032C */
    REG_R_TNR_LUMA_ENHANCEMENT
        TNR_LUMA_ENHANCEMENT;                                   /* 0x00000330 */
    REG_R_TNR_LUMA_EE_CURVE_0
        TNR_LUMA_EE_CURVE_0;                                    /* 0x00000334 */
    REG_R_TNR_LUMA_EE_CURVE_1
        TNR_LUMA_EE_CURVE_1;                                    /* 0x00000338 */
    REG_R_TNR_LUMA_EE_CURVE_2
        TNR_LUMA_EE_CURVE_2;                                    /* 0x0000033C */
    REG_R_TNR_LUMA_EE_CURVE_3
        TNR_LUMA_EE_CURVE_3;                                    /* 0x00000340 */
    REG_R_TNR_LUMA_EE_CURVE_4
        TNR_LUMA_EE_CURVE_4;                                    /* 0x00000344 */
    REG_R_TNR_LUMA_EE_CURVE_5
        TNR_LUMA_EE_CURVE_5;                                    /* 0x00000348 */
    REG_R_TNR_LUMA_EE_CURVE_6
        TNR_LUMA_EE_CURVE_6;                                    /* 0x0000034C */
    REG_R_TNR_LUMA_EE_CURVE_7
        TNR_LUMA_EE_CURVE_7;                                    /* 0x00000350 */
    REG_R_TNR_LUMA_EE_CURVE_8
        TNR_LUMA_EE_CURVE_8;                                    /* 0x00000354 */
    REG_R_TNR_LUMA_EE_CURVE_9
        TNR_LUMA_EE_CURVE_9;                                    /* 0x00000358 */
    REG_R_TNR_LUMA_EE_CURVE_10
        TNR_LUMA_EE_CURVE_10;                                   /* 0x0000035C */
    REG_R_TNR_LUMA_EE_CURVE_11
        TNR_LUMA_EE_CURVE_11;                                   /* 0x00000360 */
    REG_R_TNR_LUMA_EE_CURVE_12
        TNR_LUMA_EE_CURVE_12;                                   /* 0x00000364 */
    REG_R_TNR_LUMA_EE_CURVE_13
        TNR_LUMA_EE_CURVE_13;                                   /* 0x00000368 */
    REG_R_TNR_LUMA_EE_CURVE_14
        TNR_LUMA_EE_CURVE_14;                                   /* 0x0000036C */
    REG_R_TNR_LUMA_EE_CURVE_15
        TNR_LUMA_EE_CURVE_15;                                   /* 0x00000370 */
    REG_R_TNR_LUMA_EE_CURVE_16
        TNR_LUMA_EE_CURVE_16;                                   /* 0x00000374 */
    REG_R_TNR_LUMA_EE_CURVE_17
        TNR_LUMA_EE_CURVE_17;                                   /* 0x00000378 */
    REG_R_TNR_LUMA_EE_CURVE_18
        TNR_LUMA_EE_CURVE_18;                                   /* 0x0000037C */
    REG_R_TNR_LUMA_EE_CURVE_19
        TNR_LUMA_EE_CURVE_19;                                   /* 0x00000380 */
    REG_R_TNR_LUMA_EE_CURVE_20
        TNR_LUMA_EE_CURVE_20;                                   /* 0x00000384 */
    REG_R_TNR_LUMA_EE_CURVE_21
        TNR_LUMA_EE_CURVE_21;                                   /* 0x00000388 */
    REG_R_TNR_LUMA_EE_CURVE_22
        TNR_LUMA_EE_CURVE_22;                                   /* 0x0000038C */
    REG_R_TNR_LUMA_EE_CURVE_23
        TNR_LUMA_EE_CURVE_23;                                   /* 0x00000390 */
    REG_R_TNR_LUMA_EE_CURVE_24
        TNR_LUMA_EE_CURVE_24;                                   /* 0x00000394 */
    REG_R_TNR_LUMA_EE_CURVE_25
        TNR_LUMA_EE_CURVE_25;                                   /* 0x00000398 */
    REG_R_TNR_LUMA_EE_CURVE_26
        TNR_LUMA_EE_CURVE_26;                                   /* 0x0000039C */
    REG_R_TNR_LUMA_EE_CURVE_27
        TNR_LUMA_EE_CURVE_27;                                   /* 0x000003A0 */
    REG_R_TNR_LUMA_EE_CURVE_28
        TNR_LUMA_EE_CURVE_28;                                   /* 0x000003A4 */
    REG_R_TNR_LUMA_EE_CURVE_29
        TNR_LUMA_EE_CURVE_29;                                   /* 0x000003A8 */
    REG_R_TNR_LUMA_EE_CURVE_30
        TNR_LUMA_EE_CURVE_30;                                   /* 0x000003AC */
    REG_R_TNR_LUMA_EE_CURVE_31
        TNR_LUMA_EE_CURVE_31;                                   /* 0x000003B0 */
    REG_R_TNR_NEW_EDGE_CONF_0
        TNR_NEW_EDGE_CONF_0;                                    /* 0x000003B4 */
    REG_R_TNR_NEW_EDGE_CONF_1
        TNR_NEW_EDGE_CONF_1;                                    /* 0x000003B8 */
    REG_R_TNR_MOTION_DETECTION_0
        TNR_MOTION_DETECTION_0;                                 /* 0x000003BC */
    REG_R_TNR_MOTION_DETECTION_1
        TNR_MOTION_DETECTION_1;                                 /* 0x000003C0 */
    REG_R_TNR_MOTION_DETECTION_2
        TNR_MOTION_DETECTION_2;                                 /* 0x000003C4 */
    REG_R_TNR_FD_ADAPTIVE_ADJUSTMENT_0
        TNR_FD_ADAPTIVE_ADJUSTMENT_0;                           /* 0x000003C8 */
    REG_R_TNR_FD_ADAPTIVE_ADJUSTMENT_1
        TNR_FD_ADAPTIVE_ADJUSTMENT_1;                           /* 0x000003CC */
    REG_R_TNR_GD_ADAPTIVE_ADJUSTMENT_0
        TNR_GD_ADAPTIVE_ADJUSTMENT_0;                           /* 0x000003D0 */
    REG_R_TNR_GD_ADAPTIVE_ADJUSTMENT_1
        TNR_GD_ADAPTIVE_ADJUSTMENT_1;                           /* 0x000003D4 */
    REG_R_TNR_MD_ADAPTIVE_ADJUSTMENT_0
        TNR_MD_ADAPTIVE_ADJUSTMENT_0;                           /* 0x000003D8 */
    REG_R_TNR_MD_ADAPTIVE_ADJUSTMENT_1
        TNR_MD_ADAPTIVE_ADJUSTMENT_1;                           /* 0x000003DC */
    REG_R_TNR_MD_ADAPTIVE_ADJUSTMENT_2
        TNR_MD_ADAPTIVE_ADJUSTMENT_2;                           /* 0x000003E0 */
    REG_R_TNR_MD_ADAPTIVE_ADJUSTMENT_3
        TNR_MD_ADAPTIVE_ADJUSTMENT_3;                           /* 0x000003E4 */
    REG_R_TNR_RD_ADAPTIVE_ADJUSTMENT_0
        TNR_RD_ADAPTIVE_ADJUSTMENT_0;                           /* 0x000003E8 */
    REG_R_TNR_RESIDUE_DIFFERENCE2
        TNR_RESIDUE_DIFFERENCE2;                                /* 0x000003EC */
    REG_R_TNR_ACCUMULATION
        TNR_ACCUMULATION;                                       /* 0x000003F0 */
    REG_R_TNR_BACKGROUND_PROTECTION3
        TNR_BACKGROUND_PROTECTION3;                             /* 0x000003F4 */
    REG_R_TNR_SINGLE_SCALE_ALPHA
        TNR_SINGLE_SCALE_ALPHA;                                 /* 0x000003F8 */
    REG_R_TNR_STNLM_0
        TNR_STNLM_0;                                            /* 0x000003FC */
    REG_R_TNR_STNLM_1
        TNR_STNLM_1;                                            /* 0x00000400 */
    REG_R_TNR_STNLM_2
        TNR_STNLM_2;                                            /* 0x00000404 */
    REG_R_TNR_STNLM_3
        TNR_STNLM_3;                                            /* 0x00000408 */
    REG_R_TNR_STNLM_4
        TNR_STNLM_4;                                            /* 0x0000040C */
    REG_R_TNR_STNLM_5
        TNR_STNLM_5;                                            /* 0x00000410 */
    REG_R_TNR_STNLM_6
        TNR_STNLM_6;                                            /* 0x00000414 */
    REG_R_TNR_DYNAMIC_MAX_ALPHA_0
        TNR_DYNAMIC_MAX_ALPHA_0;                                /* 0x00000418 */
    REG_R_TNR_DYNAMIC_MAX_ALPHA_1
        TNR_DYNAMIC_MAX_ALPHA_1;                                /* 0x0000041C */
    REG_R_TNR_DYNAMIC_MAX_ALPHA_2
        TNR_DYNAMIC_MAX_ALPHA_2;                                /* 0x00000420 */
    REG_R_TNR_DYNAMIC_MAX_ALPHA_3
        TNR_DYNAMIC_MAX_ALPHA_3;                                /* 0x00000424 */
    REG_R_TNR_DYNAMIC_MAX_ALPHA_4
        TNR_DYNAMIC_MAX_ALPHA_4;                                /* 0x00000428 */
    REG_R_TNR_DYNAMIC_MAX_ALPHA_5
        TNR_DYNAMIC_MAX_ALPHA_5;                                /* 0x0000042C */
    REG_R_TNR_FREQ_NR_0
        TNR_FREQ_NR_0;                                          /* 0x00000430 */
    REG_R_TNR_FREQ_NR_1
        TNR_FREQ_NR_1;                                          /* 0x00000434 */
    REG_R_TNR_FREQ_NR_2
        TNR_FREQ_NR_2;                                          /* 0x00000438 */
    REG_R_TNR_FALLBACK
        TNR_FALLBACK;                                           /* 0x0000043C */
    REG_R_TNR_DIFF_MAP_GEN
        TNR_DIFF_MAP_GEN;                                       /* 0x00000440 */
    REG_R_TNR_MULTISCALE_ACCUMULATION
        TNR_MULTISCALE_ACCUMULATION;                            /* 0x00000444 */
    REG_R_TNR_NLM_THR_1
        TNR_NLM_THR_1;                                          /* 0x00000448 */
    REG_R_TNR_NLM_THR_2
        TNR_NLM_THR_2;                                          /* 0x0000044C */
    REG_R_TNR_GF_EXP_CURVE_0
        TNR_GF_EXP_CURVE_0;                                     /* 0x00000450 */
    REG_R_TNR_GF_EXP_CURVE_1
        TNR_GF_EXP_CURVE_1;                                     /* 0x00000454 */
    REG_R_TNR_GF_EXP_CURVE_2
        TNR_GF_EXP_CURVE_2;                                     /* 0x00000458 */
    REG_R_TNR_GF_EXP_CURVE_3
        TNR_GF_EXP_CURVE_3;                                     /* 0x0000045C */
    REG_R_TNR_GF_EXP_CURVE_4
        TNR_GF_EXP_CURVE_4;                                     /* 0x00000460 */
    REG_R_TNR_GF_EXP_CURVE_5
        TNR_GF_EXP_CURVE_5;                                     /* 0x00000464 */
    REG_R_TNR_GF_EXP_CURVE_6
        TNR_GF_EXP_CURVE_6;                                     /* 0x00000468 */
    REG_R_TNR_GF_EXP_CURVE_7
        TNR_GF_EXP_CURVE_7;                                     /* 0x0000046C */
    REG_R_TNR_GF_EXP_CURVE_8
        TNR_GF_EXP_CURVE_8;                                     /* 0x00000470 */
    REG_R_TNR_GF_EXP_CURVE_9
        TNR_GF_EXP_CURVE_9;                                     /* 0x00000474 */
    REG_R_TNR_GF_EXP_CURVE_10
        TNR_GF_EXP_CURVE_10;                                    /* 0x00000478 */
    REG_R_TNR_GF_EXP_CURVE_11
        TNR_GF_EXP_CURVE_11;                                    /* 0x0000047C */
    REG_R_TNR_GF_EXP_CURVE_12
        TNR_GF_EXP_CURVE_12;                                    /* 0x00000480 */
    REG_R_TNR_GF_EXP_CURVE_13
        TNR_GF_EXP_CURVE_13;                                    /* 0x00000484 */
    REG_R_TNR_GF_EXP_CURVE_14
        TNR_GF_EXP_CURVE_14;                                    /* 0x00000488 */
    REG_R_TNR_GF_EXP_CURVE_15
        TNR_GF_EXP_CURVE_15;                                    /* 0x0000048C */
    REG_R_TNR_GF_EXP_CURVE_16
        TNR_GF_EXP_CURVE_16;                                    /* 0x00000490 */
    REG_R_TNR_GF_EXP_CURVE_17
        TNR_GF_EXP_CURVE_17;                                    /* 0x00000494 */
    REG_R_TNR_GF_EXP_CURVE_18
        TNR_GF_EXP_CURVE_18;                                    /* 0x00000498 */
    REG_R_TNR_GF_EXP_CURVE_19
        TNR_GF_EXP_CURVE_19;                                    /* 0x0000049C */
    REG_R_TNR_GF_EXP_CURVE_20
        TNR_GF_EXP_CURVE_20;                                    /* 0x000004A0 */
    REG_R_TNR_GF_EXP_CURVE_21
        TNR_GF_EXP_CURVE_21;                                    /* 0x000004A4 */
    REG_R_TNR_GF_EXP_CURVE_22
        TNR_GF_EXP_CURVE_22;                                    /* 0x000004A8 */
    REG_R_TNR_GF_EXP_CURVE_23
        TNR_GF_EXP_CURVE_23;                                    /* 0x000004AC */
    REG_R_TNR_GF_EXP_CURVE_24
        TNR_GF_EXP_CURVE_24;                                    /* 0x000004B0 */
    REG_R_TNR_GF_EXP_CURVE_25
        TNR_GF_EXP_CURVE_25;                                    /* 0x000004B4 */
    REG_R_TNR_GF_EXP_CURVE_26
        TNR_GF_EXP_CURVE_26;                                    /* 0x000004B8 */
    REG_R_TNR_GF_EXP_CURVE_27
        TNR_GF_EXP_CURVE_27;                                    /* 0x000004BC */
    REG_R_TNR_GF_EXP_CURVE_28
        TNR_GF_EXP_CURVE_28;                                    /* 0x000004C0 */
    REG_R_TNR_GF_EXP_CURVE_29
        TNR_GF_EXP_CURVE_29;                                    /* 0x000004C4 */
    REG_R_TNR_GF_EXP_CURVE_30
        TNR_GF_EXP_CURVE_30;                                    /* 0x000004C8 */
    REG_R_TNR_GF_EXP_CURVE_31
        TNR_GF_EXP_CURVE_31;                                    /* 0x000004CC */
    REG_R_TNR_GF_EXP_CURVE_32
        TNR_GF_EXP_CURVE_32;                                    /* 0x000004D0 */
    REG_R_TNR_GF_EXP_CURVE_33
        TNR_GF_EXP_CURVE_33;                                    /* 0x000004D4 */
    REG_R_TNR_GF_EXP_CURVE_34
        TNR_GF_EXP_CURVE_34;                                    /* 0x000004D8 */
    REG_R_TNR_GF_EXP_CURVE_35
        TNR_GF_EXP_CURVE_35;                                    /* 0x000004DC */
    REG_R_TNR_GF_EXP_CURVE_36
        TNR_GF_EXP_CURVE_36;                                    /* 0x000004E0 */
    REG_R_TNR_GF_EXP_CURVE_37
        TNR_GF_EXP_CURVE_37;                                    /* 0x000004E4 */
    REG_R_TNR_GF_EXP_CURVE_38
        TNR_GF_EXP_CURVE_38;                                    /* 0x000004E8 */
    REG_R_TNR_GF_EXP_CURVE_39
        TNR_GF_EXP_CURVE_39;                                    /* 0x000004EC */
    REG_R_TNR_GF_EXP_CURVE_40
        TNR_GF_EXP_CURVE_40;                                    /* 0x000004F0 */
    REG_R_TNR_GF_EXP_CURVE_41
        TNR_GF_EXP_CURVE_41;                                    /* 0x000004F4 */
    REG_R_TNR_GF_EXP_CURVE_42
        TNR_GF_EXP_CURVE_42;                                    /* 0x000004F8 */
    REG_R_TNR_GF_EXP_CURVE_43
        TNR_GF_EXP_CURVE_43;                                    /* 0x000004FC */
    REG_R_TNR_GF_EXP_CURVE_44
        TNR_GF_EXP_CURVE_44;                                    /* 0x00000500 */
    REG_R_TNR_GF_EXP_CURVE_45
        TNR_GF_EXP_CURVE_45;                                    /* 0x00000504 */
    REG_R_TNR_GF_EXP_CURVE_46
        TNR_GF_EXP_CURVE_46;                                    /* 0x00000508 */
    REG_R_TNR_GF_EXP_CURVE_47
        TNR_GF_EXP_CURVE_47;                                    /* 0x0000050C */
    REG_R_TNR_GF_EXP_CURVE_48
        TNR_GF_EXP_CURVE_48;                                    /* 0x00000510 */
    REG_R_TNR_GF_EXP_CURVE_49
        TNR_GF_EXP_CURVE_49;                                    /* 0x00000514 */
    REG_R_TNR_GF_EXP_CURVE_50
        TNR_GF_EXP_CURVE_50;                                    /* 0x00000518 */
    REG_R_TNR_GF_EXP_CURVE_51
        TNR_GF_EXP_CURVE_51;                                    /* 0x0000051C */
    REG_R_TNR_GF_EXP_CURVE_52
        TNR_GF_EXP_CURVE_52;                                    /* 0x00000520 */
    REG_R_TNR_GF_EXP_CURVE_53
        TNR_GF_EXP_CURVE_53;                                    /* 0x00000524 */
    REG_R_TNR_GF_EXP_CURVE_54
        TNR_GF_EXP_CURVE_54;                                    /* 0x00000528 */
    REG_R_TNR_GF_EXP_CURVE_55
        TNR_GF_EXP_CURVE_55;                                    /* 0x0000052C */
    REG_R_TNR_GF_EXP_CURVE_56
        TNR_GF_EXP_CURVE_56;                                    /* 0x00000530 */
    REG_R_TNR_GF_EXP_CURVE_57
        TNR_GF_EXP_CURVE_57;                                    /* 0x00000534 */
    REG_R_TNR_GF_EXP_CURVE_58
        TNR_GF_EXP_CURVE_58;                                    /* 0x00000538 */
    REG_R_TNR_GF_EXP_CURVE_59
        TNR_GF_EXP_CURVE_59;                                    /* 0x0000053C */
    REG_R_TNR_GF_EXP_CURVE_60
        TNR_GF_EXP_CURVE_60;                                    /* 0x00000540 */
    REG_R_TNR_GF_EXP_CURVE_61
        TNR_GF_EXP_CURVE_61;                                    /* 0x00000544 */
    REG_R_TNR_GF_EXP_CURVE_62
        TNR_GF_EXP_CURVE_62;                                    /* 0x00000548 */
    REG_R_TNR_GF_EXP_CURVE_63
        TNR_GF_EXP_CURVE_63;                                    /* 0x0000054C */
    REG_R_TNR_GF_EXP_CURVE_64
        TNR_GF_EXP_CURVE_64;                                    /* 0x00000550 */
    REG_R_TNR_GF_EXP_CURVE_65
        TNR_GF_EXP_CURVE_65;                                    /* 0x00000554 */
    REG_R_TNR_GF_EXP_CURVE_66
        TNR_GF_EXP_CURVE_66;                                    /* 0x00000558 */
    REG_R_TNR_GF_EXP_CURVE_67
        TNR_GF_EXP_CURVE_67;                                    /* 0x0000055C */
    REG_R_TNR_GF_EXP_CURVE_68
        TNR_GF_EXP_CURVE_68;                                    /* 0x00000560 */
    REG_R_TNR_GF_EXP_CURVE_69
        TNR_GF_EXP_CURVE_69;                                    /* 0x00000564 */
    REG_R_TNR_GF_EXP_CURVE_70
        TNR_GF_EXP_CURVE_70;                                    /* 0x00000568 */
    REG_R_TNR_GF_EXP_CURVE_71
        TNR_GF_EXP_CURVE_71;                                    /* 0x0000056C */
    REG_R_TNR_GF_EXP_CURVE_72
        TNR_GF_EXP_CURVE_72;                                    /* 0x00000570 */
    REG_R_TNR_GF_EXP_CURVE_73
        TNR_GF_EXP_CURVE_73;                                    /* 0x00000574 */
    REG_R_TNR_GF_EXP_CURVE_74
        TNR_GF_EXP_CURVE_74;                                    /* 0x00000578 */
    REG_R_TNR_GF_EXP_CURVE_75
        TNR_GF_EXP_CURVE_75;                                    /* 0x0000057C */
    REG_R_TNR_GF_EXP_CURVE_76
        TNR_GF_EXP_CURVE_76;                                    /* 0x00000580 */
    REG_R_TNR_GF_EXP_CURVE_77
        TNR_GF_EXP_CURVE_77;                                    /* 0x00000584 */
    REG_R_TNR_GF_EXP_CURVE_78
        TNR_GF_EXP_CURVE_78;                                    /* 0x00000588 */
    REG_R_TNR_GF_EXP_CURVE_79
        TNR_GF_EXP_CURVE_79;                                    /* 0x0000058C */
    REG_R_TNR_GF_EXP_CURVE_80
        TNR_GF_EXP_CURVE_80;                                    /* 0x00000590 */
    REG_R_TNR_GF_EXP_CURVE_81
        TNR_GF_EXP_CURVE_81;                                    /* 0x00000594 */
    REG_R_TNR_GF_EXP_CURVE_82
        TNR_GF_EXP_CURVE_82;                                    /* 0x00000598 */
    REG_R_TNR_GF_EXP_CURVE_83
        TNR_GF_EXP_CURVE_83;                                    /* 0x0000059C */
    REG_R_TNR_GF_EXP_CURVE_84
        TNR_GF_EXP_CURVE_84;                                    /* 0x000005A0 */
    REG_R_TNR_GF_EXP_CURVE_85
        TNR_GF_EXP_CURVE_85;                                    /* 0x000005A4 */
    REG_R_TNR_GF_EXP_CURVE_86
        TNR_GF_EXP_CURVE_86;                                    /* 0x000005A8 */
    REG_R_TNR_GF_EXP_CURVE_87
        TNR_GF_EXP_CURVE_87;                                    /* 0x000005AC */
    REG_R_TNR_GF_EXP_CURVE_88
        TNR_GF_EXP_CURVE_88;                                    /* 0x000005B0 */
    REG_R_TNR_GF_EXP_CURVE_89
        TNR_GF_EXP_CURVE_89;                                    /* 0x000005B4 */
    REG_R_TNR_GF_EXP_CURVE_90
        TNR_GF_EXP_CURVE_90;                                    /* 0x000005B8 */
    REG_R_TNR_GF_EXP_CURVE_91
        TNR_GF_EXP_CURVE_91;                                    /* 0x000005BC */
    REG_R_TNR_GF_EXP_CURVE_92
        TNR_GF_EXP_CURVE_92;                                    /* 0x000005C0 */
    REG_R_TNR_GF_EXP_CURVE_93
        TNR_GF_EXP_CURVE_93;                                    /* 0x000005C4 */
    REG_R_TNR_GF_EXP_CURVE_94
        TNR_GF_EXP_CURVE_94;                                    /* 0x000005C8 */
    REG_R_TNR_GF_EXP_CURVE_95
        TNR_GF_EXP_CURVE_95;                                    /* 0x000005CC */
    REG_R_TNR_GF_EXP_CURVE_96
        TNR_GF_EXP_CURVE_96;                                    /* 0x000005D0 */
    REG_R_TNR_GF_EXP_CURVE_97
        TNR_GF_EXP_CURVE_97;                                    /* 0x000005D4 */
    REG_R_TNR_GF_EXP_CURVE_98
        TNR_GF_EXP_CURVE_98;                                    /* 0x000005D8 */
    REG_R_TNR_GF_EXP_CURVE_99
        TNR_GF_EXP_CURVE_99;                                    /* 0x000005DC */
    REG_R_TNR_GF_EXP_CURVE_100
        TNR_GF_EXP_CURVE_100;                                   /* 0x000005E0 */
    REG_R_TNR_GF_EXP_CURVE_101
        TNR_GF_EXP_CURVE_101;                                   /* 0x000005E4 */
    REG_R_TNR_GF_EXP_CURVE_102
        TNR_GF_EXP_CURVE_102;                                   /* 0x000005E8 */
    REG_R_TNR_GF_EXP_CURVE_103
        TNR_GF_EXP_CURVE_103;                                   /* 0x000005EC */
    REG_R_TNR_GF_EXP_CURVE_104
        TNR_GF_EXP_CURVE_104;                                   /* 0x000005F0 */
    REG_R_TNR_GF_EXP_CURVE_105
        TNR_GF_EXP_CURVE_105;                                   /* 0x000005F4 */
    REG_R_TNR_GF_EXP_CURVE_106
        TNR_GF_EXP_CURVE_106;                                   /* 0x000005F8 */
    REG_R_TNR_GF_EXP_CURVE_107
        TNR_GF_EXP_CURVE_107;                                   /* 0x000005FC */
    REG_R_TNR_GF_EXP_CURVE_108
        TNR_GF_EXP_CURVE_108;                                   /* 0x00000600 */
    REG_R_TNR_GF_EXP_CURVE_109
        TNR_GF_EXP_CURVE_109;                                   /* 0x00000604 */
    REG_R_TNR_GF_EXP_CURVE_110
        TNR_GF_EXP_CURVE_110;                                   /* 0x00000608 */
    REG_R_TNR_GF_EXP_CURVE_111
        TNR_GF_EXP_CURVE_111;                                   /* 0x0000060C */
    REG_R_TNR_GF_EXP_CURVE_112
        TNR_GF_EXP_CURVE_112;                                   /* 0x00000610 */
    REG_R_TNR_GF_EXP_CURVE_113
        TNR_GF_EXP_CURVE_113;                                   /* 0x00000614 */
    REG_R_TNR_GF_EXP_CURVE_114
        TNR_GF_EXP_CURVE_114;                                   /* 0x00000618 */
    REG_R_TNR_GF_EXP_CURVE_115
        TNR_GF_EXP_CURVE_115;                                   /* 0x0000061C */
    REG_R_TNR_GF_EXP_CURVE_116
        TNR_GF_EXP_CURVE_116;                                   /* 0x00000620 */
    REG_R_TNR_GF_EXP_CURVE_117
        TNR_GF_EXP_CURVE_117;                                   /* 0x00000624 */
    REG_R_TNR_GF_EXP_CURVE_118
        TNR_GF_EXP_CURVE_118;                                   /* 0x00000628 */
    REG_R_TNR_GF_EXP_CURVE_119
        TNR_GF_EXP_CURVE_119;                                   /* 0x0000062C */
    REG_R_TNR_GF_EXP_CURVE_120
        TNR_GF_EXP_CURVE_120;                                   /* 0x00000630 */
    REG_R_TNR_GF_EXP_CURVE_121
        TNR_GF_EXP_CURVE_121;                                   /* 0x00000634 */
    REG_R_TNR_GF_EXP_CURVE_122
        TNR_GF_EXP_CURVE_122;                                   /* 0x00000638 */
    REG_R_TNR_GF_EXP_CURVE_123
        TNR_GF_EXP_CURVE_123;                                   /* 0x0000063C */
    REG_R_TNR_GF_EXP_CURVE_124
        TNR_GF_EXP_CURVE_124;                                   /* 0x00000640 */
    REG_R_TNR_GF_EXP_CURVE_125
        TNR_GF_EXP_CURVE_125;                                   /* 0x00000644 */
    REG_R_TNR_GF_EXP_CURVE_126
        TNR_GF_EXP_CURVE_126;                                   /* 0x00000648 */
    REG_R_TNR_GF_EXP_CURVE_127
        TNR_GF_EXP_CURVE_127;                                   /* 0x0000064C */
    REG_R_TNR_GF_EXP_CURVE_128
        TNR_GF_EXP_CURVE_128;                                   /* 0x00000650 */
    REG_R_TNR_GF_EXP_CURVE_129
        TNR_GF_EXP_CURVE_129;                                   /* 0x00000654 */
    REG_R_TNR_GF_EXP_CURVE_130
        TNR_GF_EXP_CURVE_130;                                   /* 0x00000658 */
    REG_R_TNR_GF_EXP_CURVE_131
        TNR_GF_EXP_CURVE_131;                                   /* 0x0000065C */
    REG_R_TNR_GF_EXP_CURVE_132
        TNR_GF_EXP_CURVE_132;                                   /* 0x00000660 */
    REG_R_TNR_GF_EXP_CURVE_133
        TNR_GF_EXP_CURVE_133;                                   /* 0x00000664 */
    REG_R_TNR_GF_EXP_CURVE_134
        TNR_GF_EXP_CURVE_134;                                   /* 0x00000668 */
    REG_R_TNR_GF_EXP_CURVE_135
        TNR_GF_EXP_CURVE_135;                                   /* 0x0000066C */
    REG_R_TNR_GF_EXP_CURVE_136
        TNR_GF_EXP_CURVE_136;                                   /* 0x00000670 */
    REG_R_TNR_GF_EXP_CURVE_137
        TNR_GF_EXP_CURVE_137;                                   /* 0x00000674 */
    REG_R_TNR_GF_EXP_CURVE_138
        TNR_GF_EXP_CURVE_138;                                   /* 0x00000678 */
    REG_R_TNR_GF_EXP_CURVE_139
        TNR_GF_EXP_CURVE_139;                                   /* 0x0000067C */
    REG_R_TNR_GF_EXP_CURVE_140
        TNR_GF_EXP_CURVE_140;                                   /* 0x00000680 */
    REG_R_TNR_GF_EXP_CURVE_141
        TNR_GF_EXP_CURVE_141;                                   /* 0x00000684 */
    REG_R_TNR_GF_EXP_CURVE_142
        TNR_GF_EXP_CURVE_142;                                   /* 0x00000688 */
    REG_R_TNR_GF_EXP_CURVE_143
        TNR_GF_EXP_CURVE_143;                                   /* 0x0000068C */
    REG_R_TNR_GF_EXP_CURVE_144
        TNR_GF_EXP_CURVE_144;                                   /* 0x00000690 */
    REG_R_TNR_GF_EXP_CURVE_145
        TNR_GF_EXP_CURVE_145;                                   /* 0x00000694 */
    REG_R_TNR_GF_EXP_CURVE_146
        TNR_GF_EXP_CURVE_146;                                   /* 0x00000698 */
    REG_R_TNR_GF_EXP_CURVE_147
        TNR_GF_EXP_CURVE_147;                                   /* 0x0000069C */
    REG_R_TNR_GF_EXP_CURVE_148
        TNR_GF_EXP_CURVE_148;                                   /* 0x000006A0 */
    REG_R_TNR_GF_EXP_CURVE_149
        TNR_GF_EXP_CURVE_149;                                   /* 0x000006A4 */
    REG_R_TNR_GF_EXP_CURVE_150
        TNR_GF_EXP_CURVE_150;                                   /* 0x000006A8 */
    REG_R_TNR_GF_EXP_CURVE_151
        TNR_GF_EXP_CURVE_151;                                   /* 0x000006AC */
    REG_R_TNR_GF_EXP_CURVE_152
        TNR_GF_EXP_CURVE_152;                                   /* 0x000006B0 */
    REG_R_TNR_GF_EXP_CURVE_153
        TNR_GF_EXP_CURVE_153;                                   /* 0x000006B4 */
    REG_R_TNR_GF_EXP_CURVE_154
        TNR_GF_EXP_CURVE_154;                                   /* 0x000006B8 */
    REG_R_TNR_GF_EXP_CURVE_155
        TNR_GF_EXP_CURVE_155;                                   /* 0x000006BC */
    REG_R_TNR_GF_EXP_CURVE_156
        TNR_GF_EXP_CURVE_156;                                   /* 0x000006C0 */
    REG_R_TNR_GF_EXP_CURVE_157
        TNR_GF_EXP_CURVE_157;                                   /* 0x000006C4 */
    REG_R_TNR_GF_EXP_CURVE_158
        TNR_GF_EXP_CURVE_158;                                   /* 0x000006C8 */
    REG_R_TNR_GF_EXP_CURVE_159
        TNR_GF_EXP_CURVE_159;                                   /* 0x000006CC */
    REG_R_TNR_GF_EXP_CURVE_160
        TNR_GF_EXP_CURVE_160;                                   /* 0x000006D0 */
    REG_R_TNR_GF_EXP_CURVE_161
        TNR_GF_EXP_CURVE_161;                                   /* 0x000006D4 */
    REG_R_TNR_GF_EXP_CURVE_162
        TNR_GF_EXP_CURVE_162;                                   /* 0x000006D8 */
    REG_R_TNR_GF_EXP_CURVE_163
        TNR_GF_EXP_CURVE_163;                                   /* 0x000006DC */
    REG_R_TNR_GF_EXP_CURVE_164
        TNR_GF_EXP_CURVE_164;                                   /* 0x000006E0 */
    REG_R_TNR_GF_EXP_CURVE_165
        TNR_GF_EXP_CURVE_165;                                   /* 0x000006E4 */
    REG_R_TNR_GF_EXP_CURVE_166
        TNR_GF_EXP_CURVE_166;                                   /* 0x000006E8 */
    REG_R_TNR_GF_EXP_CURVE_167
        TNR_GF_EXP_CURVE_167;                                   /* 0x000006EC */
    REG_R_TNR_GF_EXP_CURVE_168
        TNR_GF_EXP_CURVE_168;                                   /* 0x000006F0 */
    REG_R_TNR_GF_EXP_CURVE_169
        TNR_GF_EXP_CURVE_169;                                   /* 0x000006F4 */
    REG_R_TNR_GF_EXP_CURVE_170
        TNR_GF_EXP_CURVE_170;                                   /* 0x000006F8 */
    REG_R_TNR_GF_EXP_CURVE_171
        TNR_GF_EXP_CURVE_171;                                   /* 0x000006FC */
    REG_R_TNR_GF_EXP_CURVE_172
        TNR_GF_EXP_CURVE_172;                                   /* 0x00000700 */
    REG_R_TNR_GF_EXP_CURVE_173
        TNR_GF_EXP_CURVE_173;                                   /* 0x00000704 */
    REG_R_TNR_GF_EXP_CURVE_174
        TNR_GF_EXP_CURVE_174;                                   /* 0x00000708 */
    REG_R_TNR_GF_EXP_CURVE_175
        TNR_GF_EXP_CURVE_175;                                   /* 0x0000070C */
    REG_R_TNR_GF_EXP_CURVE_176
        TNR_GF_EXP_CURVE_176;                                   /* 0x00000710 */
    REG_R_TNR_GF_EXP_CURVE_177
        TNR_GF_EXP_CURVE_177;                                   /* 0x00000714 */
    REG_R_TNR_GF_EXP_CURVE_178
        TNR_GF_EXP_CURVE_178;                                   /* 0x00000718 */
    REG_R_TNR_GF_EXP_CURVE_179
        TNR_GF_EXP_CURVE_179;                                   /* 0x0000071C */
    REG_R_TNR_GF_EXP_CURVE_180
        TNR_GF_EXP_CURVE_180;                                   /* 0x00000720 */
    REG_R_TNR_GF_EXP_CURVE_181
        TNR_GF_EXP_CURVE_181;                                   /* 0x00000724 */
    REG_R_TNR_GF_EXP_CURVE_182
        TNR_GF_EXP_CURVE_182;                                   /* 0x00000728 */
    REG_R_TNR_GF_EXP_CURVE_183
        TNR_GF_EXP_CURVE_183;                                   /* 0x0000072C */
    REG_R_TNR_GF_EXP_CURVE_184
        TNR_GF_EXP_CURVE_184;                                   /* 0x00000730 */
    REG_R_TNR_GF_EXP_CURVE_185
        TNR_GF_EXP_CURVE_185;                                   /* 0x00000734 */
    REG_R_TNR_GF_EXP_CURVE_186
        TNR_GF_EXP_CURVE_186;                                   /* 0x00000738 */
    REG_R_TNR_GF_EXP_CURVE_187
        TNR_GF_EXP_CURVE_187;                                   /* 0x0000073C */
    REG_R_TNR_GF_EXP_CURVE_188
        TNR_GF_EXP_CURVE_188;                                   /* 0x00000740 */
    REG_R_TNR_GF_EXP_CURVE_189
        TNR_GF_EXP_CURVE_189;                                   /* 0x00000744 */
    REG_R_TNR_GF_EXP_CURVE_190
        TNR_GF_EXP_CURVE_190;                                   /* 0x00000748 */
    REG_R_TNR_GF_EXP_CURVE_191
        TNR_GF_EXP_CURVE_191;                                   /* 0x0000074C */
    REG_R_TNR_GF_EXP_CURVE_192
        TNR_GF_EXP_CURVE_192;                                   /* 0x00000750 */
    REG_R_TNR_GF_EXP_CURVE_193
        TNR_GF_EXP_CURVE_193;                                   /* 0x00000754 */
    REG_R_TNR_GF_EXP_CURVE_194
        TNR_GF_EXP_CURVE_194;                                   /* 0x00000758 */
    REG_R_TNR_GF_EXP_CURVE_195
        TNR_GF_EXP_CURVE_195;                                   /* 0x0000075C */
    REG_R_TNR_GF_EXP_CURVE_196
        TNR_GF_EXP_CURVE_196;                                   /* 0x00000760 */
    REG_R_TNR_GF_EXP_CURVE_197
        TNR_GF_EXP_CURVE_197;                                   /* 0x00000764 */
    REG_R_TNR_GF_EXP_CURVE_198
        TNR_GF_EXP_CURVE_198;                                   /* 0x00000768 */
    REG_R_TNR_GF_EXP_CURVE_199
        TNR_GF_EXP_CURVE_199;                                   /* 0x0000076C */
    REG_R_TNR_GF_EXP_CURVE_200
        TNR_GF_EXP_CURVE_200;                                   /* 0x00000770 */
    REG_R_TNR_GF_EXP_CURVE_201
        TNR_GF_EXP_CURVE_201;                                   /* 0x00000774 */
    REG_R_TNR_GF_EXP_CURVE_202
        TNR_GF_EXP_CURVE_202;                                   /* 0x00000778 */
    REG_R_TNR_GF_EXP_CURVE_203
        TNR_GF_EXP_CURVE_203;                                   /* 0x0000077C */
    REG_R_TNR_GF_EXP_CURVE_204
        TNR_GF_EXP_CURVE_204;                                   /* 0x00000780 */
    REG_R_TNR_GF_EXP_CURVE_205
        TNR_GF_EXP_CURVE_205;                                   /* 0x00000784 */
    REG_R_TNR_GF_EXP_CURVE_206
        TNR_GF_EXP_CURVE_206;                                   /* 0x00000788 */
    REG_R_TNR_GF_EXP_CURVE_207
        TNR_GF_EXP_CURVE_207;                                   /* 0x0000078C */
    REG_R_TNR_GF_EXP_CURVE_208
        TNR_GF_EXP_CURVE_208;                                   /* 0x00000790 */
    REG_R_TNR_GF_EXP_CURVE_209
        TNR_GF_EXP_CURVE_209;                                   /* 0x00000794 */
    REG_R_TNR_GF_EXP_CURVE_210
        TNR_GF_EXP_CURVE_210;                                   /* 0x00000798 */
    REG_R_TNR_GF_EXP_CURVE_211
        TNR_GF_EXP_CURVE_211;                                   /* 0x0000079C */
    REG_R_TNR_GF_EXP_CURVE_212
        TNR_GF_EXP_CURVE_212;                                   /* 0x000007A0 */
    REG_R_TNR_GF_EXP_CURVE_213
        TNR_GF_EXP_CURVE_213;                                   /* 0x000007A4 */
    REG_R_TNR_GF_EXP_CURVE_214
        TNR_GF_EXP_CURVE_214;                                   /* 0x000007A8 */
    REG_R_TNR_GF_EXP_CURVE_215
        TNR_GF_EXP_CURVE_215;                                   /* 0x000007AC */
    REG_R_TNR_GF_EXP_CURVE_216
        TNR_GF_EXP_CURVE_216;                                   /* 0x000007B0 */
    REG_R_TNR_GF_EXP_CURVE_217
        TNR_GF_EXP_CURVE_217;                                   /* 0x000007B4 */
    REG_R_TNR_GF_EXP_CURVE_218
        TNR_GF_EXP_CURVE_218;                                   /* 0x000007B8 */
    REG_R_TNR_GF_EXP_CURVE_219
        TNR_GF_EXP_CURVE_219;                                   /* 0x000007BC */
    REG_R_TNR_GF_EXP_CURVE_220
        TNR_GF_EXP_CURVE_220;                                   /* 0x000007C0 */
    REG_R_TNR_GF_EXP_CURVE_221
        TNR_GF_EXP_CURVE_221;                                   /* 0x000007C4 */
    REG_R_TNR_GF_EXP_CURVE_222
        TNR_GF_EXP_CURVE_222;                                   /* 0x000007C8 */
    REG_R_TNR_GF_EXP_CURVE_223
        TNR_GF_EXP_CURVE_223;                                   /* 0x000007CC */
    REG_R_TNR_GF_EXP_CURVE_224
        TNR_GF_EXP_CURVE_224;                                   /* 0x000007D0 */
    REG_R_TNR_GF_EXP_CURVE_225
        TNR_GF_EXP_CURVE_225;                                   /* 0x000007D4 */
    REG_R_TNR_GF_EXP_CURVE_226
        TNR_GF_EXP_CURVE_226;                                   /* 0x000007D8 */
    REG_R_TNR_GF_EXP_CURVE_227
        TNR_GF_EXP_CURVE_227;                                   /* 0x000007DC */
    REG_R_TNR_GF_EXP_CURVE_228
        TNR_GF_EXP_CURVE_228;                                   /* 0x000007E0 */
    REG_R_TNR_GF_EXP_CURVE_229
        TNR_GF_EXP_CURVE_229;                                   /* 0x000007E4 */
    REG_R_TNR_GF_EXP_CURVE_230
        TNR_GF_EXP_CURVE_230;                                   /* 0x000007E8 */
    REG_R_TNR_GF_EXP_CURVE_231
        TNR_GF_EXP_CURVE_231;                                   /* 0x000007EC */
    REG_R_TNR_GF_EXP_CURVE_232
        TNR_GF_EXP_CURVE_232;                                   /* 0x000007F0 */
    REG_R_TNR_GF_EXP_CURVE_233
        TNR_GF_EXP_CURVE_233;                                   /* 0x000007F4 */
    REG_R_TNR_GF_EXP_CURVE_234
        TNR_GF_EXP_CURVE_234;                                   /* 0x000007F8 */
    REG_R_TNR_GF_EXP_CURVE_235
        TNR_GF_EXP_CURVE_235;                                   /* 0x000007FC */
    REG_R_TNR_GF_EXP_CURVE_236
        TNR_GF_EXP_CURVE_236;                                   /* 0x00000800 */
    REG_R_TNR_GF_EXP_CURVE_237
        TNR_GF_EXP_CURVE_237;                                   /* 0x00000804 */
    REG_R_TNR_GF_EXP_CURVE_238
        TNR_GF_EXP_CURVE_238;                                   /* 0x00000808 */
    REG_R_TNR_GF_EXP_CURVE_239
        TNR_GF_EXP_CURVE_239;                                   /* 0x0000080C */
    REG_R_TNR_GF_EXP_CURVE_240
        TNR_GF_EXP_CURVE_240;                                   /* 0x00000810 */
    REG_R_TNR_GF_EXP_CURVE_241
        TNR_GF_EXP_CURVE_241;                                   /* 0x00000814 */
    REG_R_TNR_GF_EXP_CURVE_242
        TNR_GF_EXP_CURVE_242;                                   /* 0x00000818 */
    REG_R_TNR_GF_EXP_CURVE_243
        TNR_GF_EXP_CURVE_243;                                   /* 0x0000081C */
    REG_R_TNR_GF_EXP_CURVE_244
        TNR_GF_EXP_CURVE_244;                                   /* 0x00000820 */
    REG_R_TNR_GF_EXP_CURVE_245
        TNR_GF_EXP_CURVE_245;                                   /* 0x00000824 */
    REG_R_TNR_GF_EXP_CURVE_246
        TNR_GF_EXP_CURVE_246;                                   /* 0x00000828 */
    REG_R_TNR_GF_EXP_CURVE_247
        TNR_GF_EXP_CURVE_247;                                   /* 0x0000082C */
    REG_R_TNR_GF_EXP_CURVE_248
        TNR_GF_EXP_CURVE_248;                                   /* 0x00000830 */
    REG_R_TNR_GF_EXP_CURVE_249
        TNR_GF_EXP_CURVE_249;                                   /* 0x00000834 */
    REG_R_TNR_GF_EXP_CURVE_250
        TNR_GF_EXP_CURVE_250;                                   /* 0x00000838 */
    REG_R_TNR_GF_EXP_CURVE_251
        TNR_GF_EXP_CURVE_251;                                   /* 0x0000083C */
    REG_R_TNR_GF_EXP_CURVE_252
        TNR_GF_EXP_CURVE_252;                                   /* 0x00000840 */
    REG_R_TNR_GF_EXP_CURVE_253
        TNR_GF_EXP_CURVE_253;                                   /* 0x00000844 */
    REG_R_TNR_GF_EXP_CURVE_254
        TNR_GF_EXP_CURVE_254;                                   /* 0x00000848 */
    REG_R_TNR_GF_EXP_CURVE_255
        TNR_GF_EXP_CURVE_255;                                   /* 0x0000084C */
    REG_R_TNR_SLK_CEN
        TNR_SLK_CEN;                                            /* 0x00000850 */
    REG_R_TNR_SLK_RR_CON0
        TNR_SLK_RR_CON0;                                        /* 0x00000854 */
    REG_R_TNR_SLK_RR_CON1
        TNR_SLK_RR_CON1;                                        /* 0x00000858 */
    REG_R_TNR_SLK_GAIN
        TNR_SLK_GAIN;                                           /* 0x0000085C */
    REG_R_TNR_SLK_HRZ
        TNR_SLK_HRZ;                                            /* 0x00000860 */
    REG_R_TNR_SLK_VRZ
        TNR_SLK_VRZ;                                            /* 0x00000864 */
    REG_R_TNR_SLK_XOFF
        TNR_SLK_XOFF;                                           /* 0x00000868 */
    REG_R_TNR_SLK_YOFF
        TNR_SLK_YOFF;                                           /* 0x0000086C */
    REG_R_TNR_SLK_SLP_CON0
        TNR_SLK_SLP_CON0;                                       /* 0x00000870 */
    REG_R_TNR_SLK_SLP_CON1
        TNR_SLK_SLP_CON1;                                       /* 0x00000874 */
    REG_R_TNR_SLK_SLP_CON2
        TNR_SLK_SLP_CON2;                                       /* 0x00000878 */
    REG_R_TNR_SLK_SLP_CON3
        TNR_SLK_SLP_CON3;                                       /* 0x0000087C */
    REG_R_TNR_SLK_SIZE
        TNR_SLK_SIZE;                                           /* 0x00000880 */
    REG_R_TNR_SLK_ITUNE_CTRL
        TNR_SLK_ITUNE_CTRL;                                     /* 0x00000884 */
    REG_R_TNR_SLK_ITUNE_SIZE
        TNR_SLK_ITUNE_SIZE;                                     /* 0x00000888 */
    REG_R_TNR_DIV_INV1
        TNR_DIV_INV1;                                           /* 0x0000088C */
    REG_R_TNR_DIV_INV2
        TNR_DIV_INV2;                                           /* 0x00000890 */
    REG_R_TNR_DIV_INV3
        TNR_DIV_INV3;                                           /* 0x00000894 */
    REG_R_TNR_DIV_INV4
        TNR_DIV_INV4;                                           /* 0x00000898 */
    REG_R_TNR_DIV_INV5
        TNR_DIV_INV5;                                           /* 0x0000089C */
    REG_R_TNR_DE_CONF
        TNR_DE_CONF;                                            /* 0x000008A0 */
    REG_R_TNR_DE_NES0
        TNR_DE_NES0;                                            /* 0x000008A4 */
    REG_R_TNR_DE_NES1
        TNR_DE_NES1;                                            /* 0x000008A8 */
    REG_R_TNR_DE_NES2
        TNR_DE_NES2;                                            /* 0x000008AC */
    REG_R_TNR_DE_NES3
        TNR_DE_NES3;                                            /* 0x000008B0 */
    REG_R_TNR_TILE
        TNR_TILE;                                               /* 0x000008B4 */
    REG_R_TNR_ENHANCEMENT_RATE
        TNR_ENHANCEMENT_RATE;                                   /* 0x000008B8 */
    REG_R_TNR_COMPENSATION
        TNR_COMPENSATION;                                       /* 0x000008BC */
    REG_R_TNR_GD_ADAPTIVE_ADJUSTMENT_2
        TNR_GD_ADAPTIVE_ADJUSTMENT_2;                           /* 0x000008C0 */
    REG_R_TNR_NEW_EDGE_CONF_2
        TNR_NEW_EDGE_CONF_2;                                    /* 0x000008C4 */
    REG_R_TNR_VARIANCE
        TNR_VARIANCE;                                           /* 0x000008C8 */
    REG_R_TNR_YCNR_DBG_13
        TNR_YCNR_DBG_13;                                        /* 0x000008CC */
    REG_R_TNR_PADDING_1
        TNR_PADDING_1;                                          /* 0x000008D0 */
    REG_R_TNR_PADDING_2
        TNR_PADDING_2;                                          /* 0x000008D4 */
    REG_R_TNR_PADDING_3
        TNR_PADDING_3;                                          /* 0x000008D8 */
    REG_R_TNR_ME_INK
        TNR_ME_INK;                                             /* 0x000008DC */
    REG_R_TNR_ITUNE_CTRL
        TNR_ITUNE_CTRL;                                         /* 0x000008E0 */
};

/**
 * Mediatek camera wb tuning setting
 * All the member of this structure are confidential
 */
struct mtk_img_uapi_regmap_raw_wb {
    REG_R_WB_GAIN_1
        WB_GAIN_1;                                              /* 0x00000000 */
    REG_R_WB_GAIN_2
        WB_GAIN_2;                                              /* 0x00000004 */
    REG_R_WB_HLC
        WB_HLC;                                                 /* 0x00000008 */
    REG_R_WB_MULTI_EN
        WB_MULTI_EN;                                            /* 0x0000000C */
    REG_R_WB_MULTI_MODE
        WB_MULTI_MODE;                                          /* 0x00000010 */
    REG_R_WB_MULTI_GAIN0_1
        WB_MULTI_GAIN0_1;                                       /* 0x00000014 */
    REG_R_WB_MULTI_GAIN0_2
        WB_MULTI_GAIN0_2;                                       /* 0x00000018 */
    REG_R_WB_MULTI_GAIN1_1
        WB_MULTI_GAIN1_1;                                       /* 0x0000001C */
    REG_R_WB_MULTI_GAIN1_2
        WB_MULTI_GAIN1_2;                                       /* 0x00000020 */
    REG_R_WB_MULTI_GAIN2_1
        WB_MULTI_GAIN2_1;                                       /* 0x00000024 */
    REG_R_WB_MULTI_GAIN2_2
        WB_MULTI_GAIN2_2;                                       /* 0x00000028 */
    REG_R_WB_MULTI_GAIN3_1
        WB_MULTI_GAIN3_1;                                       /* 0x0000002C */
    REG_R_WB_MULTI_GAIN3_2
        WB_MULTI_GAIN3_2;                                       /* 0x00000030 */
    REG_R_WB_MULTI_GAIN4_1
        WB_MULTI_GAIN4_1;                                       /* 0x00000034 */
    REG_R_WB_MULTI_GAIN4_2
        WB_MULTI_GAIN4_2;                                       /* 0x00000038 */
    REG_R_WB_MULTI_GAIN5_1
        WB_MULTI_GAIN5_1;                                       /* 0x0000003C */
    REG_R_WB_MULTI_GAIN5_2
        WB_MULTI_GAIN5_2;                                       /* 0x00000040 */
    REG_R_WB_MULTI_NODE1
        WB_MULTI_NODE1;                                         /* 0x00000044 */
    REG_R_WB_MULTI_NODE2
        WB_MULTI_NODE2;                                         /* 0x00000048 */
    REG_R_WB_MULTI_NODE3
        WB_MULTI_NODE3;                                         /* 0x0000004C */
    REG_R_WB_MULTI_NODE4
        WB_MULTI_NODE4;                                         /* 0x00000050 */
    REG_R_WB_MULTI_SLOPE0_0
        WB_MULTI_SLOPE0_0;                                      /* 0x00000054 */
    REG_R_WB_MULTI_SLOPE0_1
        WB_MULTI_SLOPE0_1;                                      /* 0x00000058 */
    REG_R_WB_MULTI_SLOPE0_2
        WB_MULTI_SLOPE0_2;                                      /* 0x0000005C */
    REG_R_WB_MULTI_SLOPE0_3
        WB_MULTI_SLOPE0_3;                                      /* 0x00000060 */
    REG_R_WB_MULTI_SLOPE1_0
        WB_MULTI_SLOPE1_0;                                      /* 0x00000064 */
    REG_R_WB_MULTI_SLOPE1_1
        WB_MULTI_SLOPE1_1;                                      /* 0x00000068 */
    REG_R_WB_MULTI_SLOPE1_2
        WB_MULTI_SLOPE1_2;                                      /* 0x0000006C */
    REG_R_WB_MULTI_SLOPE1_3
        WB_MULTI_SLOPE1_3;                                      /* 0x00000070 */
    REG_R_WB_MULTI_SLOPE2_0
        WB_MULTI_SLOPE2_0;                                      /* 0x00000074 */
    REG_R_WB_MULTI_SLOPE2_1
        WB_MULTI_SLOPE2_1;                                      /* 0x00000078 */
    REG_R_WB_MULTI_SLOPE2_2
        WB_MULTI_SLOPE2_2;                                      /* 0x0000007C */
    REG_R_WB_MULTI_SLOPE2_3
        WB_MULTI_SLOPE2_3;                                      /* 0x00000080 */
    REG_R_WB_MULTI_SLOPE3_0
        WB_MULTI_SLOPE3_0;                                      /* 0x00000084 */
    REG_R_WB_MULTI_SLOPE3_1
        WB_MULTI_SLOPE3_1;                                      /* 0x00000088 */
    REG_R_WB_MULTI_SLOPE3_2
        WB_MULTI_SLOPE3_2;                                      /* 0x0000008C */
    REG_R_WB_MULTI_SLOPE3_3
        WB_MULTI_SLOPE3_3;                                      /* 0x00000090 */
    REG_R_WB_MULTI_SLOPE4_0
        WB_MULTI_SLOPE4_0;                                      /* 0x00000094 */
    REG_R_WB_MULTI_SLOPE4_1
        WB_MULTI_SLOPE4_1;                                      /* 0x00000098 */
    REG_R_WB_MULTI_SLOPE4_2
        WB_MULTI_SLOPE4_2;                                      /* 0x0000009C */
    REG_R_WB_MULTI_SLOPE4_3
        WB_MULTI_SLOPE4_3;                                      /* 0x000000A0 */
    REG_R_WB_CTL
        WB_CTL;                                                 /* 0x000000A4 */
    REG_R_WB_CTL2
        WB_CTL2;                                                /* 0x000000A8 */
};

#endif /* HW_IMGSTREAM_SRC_DRV_COMMON_7_0_MT8195_INCLUDE_REGMETA_MTK_IMG_REG_USER_H_ */
