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

/*__HW_ME_TUNING_H__*/
#ifndef AAA_ISPHAL_SRC_V2_0_ISP_INTERPOLATION_FW_ME_HW_ME_TUNING_H_
#define AAA_ISPHAL_SRC_V2_0_ISP_INTERPOLATION_FW_ME_HW_ME_TUNING_H_

#include <MediaTypes.h>

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
// ME
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

typedef struct {
    FIELD ME_SLK_EN : 1;
    FIELD ME_FNL_MV_FLT_EN : 1;
    FIELD rsv_2 : 30;
} TOP_T;

typedef union {
    typedef TOP_T reg_t;
    reg_t bits;
    MUINT32 val;
} ISP_HWME_TOP_T;

typedef struct {
    FIELD ME_CONF_SAD_EN : 1;
    FIELD ME_CONF_MV_EN : 1;
    FIELD ME_CONF_HARRIS_EN : 1;
    FIELD ME_CONF_MV_EDGE_EN : 1;
    FIELD ME_CONF_MV_FLT_EN : 1;
    FIELD ME_CONF_RM_OTL_BYPASS : 1;
    FIELD ME_CONF_DLT_BYPASS : 1;
    FIELD ME_CONF_LPF_BYPASS : 1;
    FIELD rsv_8 : 1;
    FIELD ME_CONF_FORCE_EN : 1;
    FIELD rsv_10 : 2;
    FIELD ME_CONF_FORCE_VAL : 8;
    FIELD rsv_20 : 12;
} CONF_CTRL_T;

typedef union {
    typedef CONF_CTRL_T reg_t;
    reg_t bits;
    MUINT32 val;
} ISP_HWME_CONF_CTRL_T;

typedef struct {
    FIELD  ME_INK_SEL : 8;
    FIELD  rsv_8 : 23;
    FIELD  ME_INK_EN : 1;
} INK_CTRL_T;

typedef union {
    typedef INK_CTRL_T reg_t;
    reg_t   bits;
    MUINT32 val;
} ISP_HWME_INK_CTRL_T;

typedef struct {
    FIELD  ME_CB_MASK : 16;
    FIELD  ME_CR_MASK : 16;
} INK_MASK_T;

typedef union {
    typedef INK_MASK_T reg_t;
    reg_t   bits;
    MUINT32 val;
} ISP_HWME_INK_MASK_T;

typedef struct {
    FIELD  ME_INK_CB0 : 16;
    FIELD  ME_INK_CB1 : 16;
} INK_COLOR0_T;

typedef union {
    typedef INK_COLOR0_T reg_t;
    reg_t   bits;
    MUINT32 val;
} ISP_HWME_INK_COLOR0_T;

typedef struct {
    FIELD  ME_INK_CB2 : 16;
    FIELD  ME_INK_CB3 : 16;
} INK_COLOR1_T;

typedef union {
    typedef INK_COLOR1_T reg_t;
    reg_t   bits;
    MUINT32 val;
} ISP_HWME_INK_COLOR1_T;

typedef struct {
    FIELD  ME_INK_CR0 : 16;
    FIELD  ME_INK_CR1 : 16;
} INK_COLOR2_T;

typedef union {
    typedef INK_COLOR2_T reg_t;
    reg_t   bits;
    MUINT32 val;
} ISP_HWME_INK_COLOR2_T;

typedef struct {
    FIELD  ME_INK_CR2 : 16;
    FIELD  ME_INK_CR3 : 16;
} INK_COLOR3_T;

typedef union {
    typedef INK_COLOR3_T reg_t;
    reg_t   bits;
    MUINT32 val;
} ISP_HWME_INK_COLOR3_T;

typedef struct {
    FIELD  ME_INK_SCAN_CNT : 3;
    FIELD  rsv_3 : 1;
    FIELD  ME_INK_MVX_OFST : 11;
    FIELD  rsv_15 : 1;
    FIELD  ME_INK_MVY_OFST : 9;
    FIELD  rsv_25 : 7;
} INK_MV_0_T;

typedef union {
    typedef INK_MV_0_T reg_t;
    reg_t   bits;
    MUINT32 val;
} ISP_HWME_INK_MV_0_T;

typedef struct {
    FIELD  ME_INK_MVX_THLZ : 8;
    FIELD  ME_INK_MVX_THLE : 8;
    FIELD  ME_INK_MVY_THLZ : 6;
    FIELD  rsv_22 : 2;
    FIELD  ME_INK_MVY_THLE : 6;
    FIELD  rsv_30 : 2;
} INK_MV_1_T;

typedef union {
    typedef INK_MV_1_T reg_t;
    reg_t   bits;
    MUINT32 val;
} ISP_HWME_INK_MV_1_T;

typedef struct {
    FIELD ME_CONF_MV_TH : 4;
    FIELD ME_CONF_MV_STEP : 8;
    FIELD ME_CONF_MV_MAX : 4;
    FIELD ME_CONF_HARRIS_OFS : 4;
    FIELD ME_CONF_MVIDX_BLD_WEIGHT : 9;
    FIELD rsv_29 : 3;
} CONF_MV_T;

typedef union {
    typedef CONF_MV_T reg_t;
    reg_t bits;
    MUINT32 val;
} ISP_HWME_CONF_MV_T;

typedef struct {
    FIELD ME_CONF_HARRIS_LUT_0 : 4;
    FIELD ME_CONF_HARRIS_LUT_1 : 4;
    FIELD ME_CONF_HARRIS_LUT_2 : 4;
    FIELD ME_CONF_HARRIS_LUT_3 : 4;
    FIELD ME_CONF_HARRIS_LUT_4 : 4;
    FIELD ME_CONF_HARRIS_LUT_5 : 4;
    FIELD ME_CONF_HARRIS_LUT_6 : 4;
    FIELD ME_CONF_HARRIS_LUT_7 : 4;
} CONF_HARRIS_1_T;

typedef union {
    typedef CONF_HARRIS_1_T reg_t;
    reg_t bits;
    MUINT32 val;
} ISP_HWME_CONF_HARRIS_1_T;

typedef struct {
    FIELD ME_CONF_HARRIS_LUT_8 : 4;
    FIELD ME_CONF_HARRIS_LUT_9 : 4;
    FIELD ME_CONF_HARRIS_LUT_10 : 4;
    FIELD ME_CONF_HARRIS_LUT_11 : 4;
    FIELD ME_CONF_HARRIS_LUT_12 : 4;
    FIELD ME_CONF_HARRIS_LUT_13 : 4;
    FIELD ME_CONF_HARRIS_LUT_14 : 4;
    FIELD ME_CONF_HARRIS_LUT_15 : 4;
} CONF_HARRIS_2_T;

typedef union {
    typedef CONF_HARRIS_2_T reg_t;
    reg_t bits;
    MUINT32 val;
} ISP_HWME_CONF_HARRIS_2_T;

typedef struct {
    FIELD ME_CONF_HARRIS_LUT_16 : 4;
    FIELD rsv_4 : 28;
} CONF_HARRIS_3_T;

typedef union {
    typedef CONF_HARRIS_3_T reg_t;
    reg_t bits;
    MUINT32 val;
} ISP_HWME_CONF_HARRIS_3_T;

typedef struct {
    FIELD ME_CONF_MV_BLK_EDGE_WD : 10;
    FIELD rsv_10 : 2;
    FIELD ME_CONF_MV_BLK_EDGE_TH : 4;
    FIELD ME_CONF_MV_BLK_EDGE_MAX : 4;
    FIELD rsv_20 : 12;
} CONF_MV_BLK_EDGE_1_T;

typedef union {
    typedef CONF_MV_BLK_EDGE_1_T reg_t;
    reg_t bits;
    MUINT32 val;
} ISP_HWME_CONF_MV_BLK_EDGE_1_T;

typedef struct {
    FIELD ME_CONF_MV_BLK_EDGE_EXT_THD0 : 5;
    FIELD rsv_5 : 3;
    FIELD ME_CONF_MV_BLK_EDGE_EXT_THD1 : 6;
    FIELD rsv_14 : 2;
    FIELD ME_CONF_MV_BLK_EDGE_EXT_THD2 : 7;
    FIELD rsv_23 : 9;
} CONF_MV_BLK_EDGE_2_T;

typedef union {
    typedef CONF_MV_BLK_EDGE_2_T reg_t;
    reg_t bits;
    MUINT32 val;
} ISP_HWME_CONF_MV_BLK_EDGE_2_T;

typedef struct {
    FIELD ME_CONF_MV_BLK_EDGE_COP_THD0 : 6;
    FIELD rsv_6 : 2;
    FIELD ME_CONF_MV_BLK_EDGE_COP_THD1 : 7;
    FIELD rsv_15 : 1;
    FIELD ME_CONF_MV_BLK_EDGE_COP_THD2 : 8;
    FIELD rsv_24 : 8;
} CONF_MV_BLK_EDGE_3_T;

typedef union {
    typedef CONF_MV_BLK_EDGE_3_T reg_t;
    reg_t bits;
    MUINT32 val;
} ISP_HWME_CONF_MV_BLK_EDGE_3_T;

typedef struct {
    FIELD ME_CONF_MV_FIL_TH : 4;
    FIELD ME_CONF_MV_FIL_MAX : 4;
    FIELD ME_CONF_MV_FIL_STEP : 8;
    FIELD rsv_16 : 16;
} CONF_MV_FIL_T;

typedef union {
    typedef CONF_MV_FIL_T reg_t;
    reg_t bits;
    MUINT32 val;
} ISP_HWME_CONF_MV_FIL_T;

typedef struct {
    FIELD ME_CONF_SAD_TH : 4;
    FIELD ME_CONF_SAD_MAX : 4;
    FIELD ME_CONF_SAD_STEP : 8;
    FIELD ME_CONF_SAD_MVVAR_THD : 4;
    FIELD rsv_20 : 11;
    FIELD ME_CONF_SAD_DOG : 1;
} CONF_SAD_T;

typedef union {
    typedef CONF_SAD_T reg_t;
    reg_t bits;
    MUINT32 val;
} ISP_HWME_CONF_SAD_T;

typedef struct {
    FIELD ME_CONF_OLT_CNT_TH : 4;
    FIELD ME_CONF_OLT_IDX_TH : 4;
    FIELD ME_CONF_DIL_CNT_TH : 2;
    FIELD rsv_10 : 2;
    FIELD ME_CONF_DIL_DST2ADJ_TH : 2;
    FIELD rsv_14 : 2;
    FIELD ME_CONF_DIL_DST1ADJ_TH : 2;
    FIELD rsv_18 : 2;
    FIELD ME_CONF_IDX2VAL_OFS : 8;
    FIELD rsv_28 : 4;
} CONF_PARAM1_T;

typedef union {
    typedef CONF_PARAM1_T reg_t;
    reg_t bits;
    MUINT32 val;
} ISP_HWME_CONF_PARAM1_T;

typedef struct {
    FIELD ME_CONF_IDX2VAL_SLP : 8;
    FIELD rsv_8 : 24;
} CONF_PARAM2_T;

typedef union {
    typedef CONF_PARAM2_T reg_t;
    reg_t bits;
    MUINT32 val;
} ISP_HWME_CONF_PARAM2_T;

typedef struct {
    FIELD ME_SAD_STEP_THD0 : 6;
    FIELD rsv_6 : 2;
    FIELD ME_SAD_STEP_THD1 : 6;
    FIELD rsv_14 : 2;
    FIELD ME_SAD_STEP_THD2 : 6;
    FIELD rsv_22 : 2;
    FIELD ME_SAD_STEP_THD3 : 6;
    FIELD rsv_30 : 2;
} CONF_SLK_SAD_1_T;

typedef union {
    typedef CONF_SLK_SAD_1_T reg_t;
    reg_t bits;
    MUINT32 val;
} ISP_HWME_CONF_SLK_SAD_1_T;

typedef struct {
    FIELD ME_SAD_STEP_THD4 : 6;
    FIELD rsv_6 : 2;
    FIELD ME_SAD_THD0 : 5;
    FIELD rsv_13 : 3;
    FIELD ME_SAD_THD1 : 5;
    FIELD rsv_21 : 3;
    FIELD ME_SAD_THD2 : 5;
    FIELD rsv_29 : 3;
} CONF_SLK_SAD_2_T;

typedef union {
    typedef CONF_SLK_SAD_2_T reg_t;
    reg_t bits;
    MUINT32 val;
} ISP_HWME_CONF_SLK_SAD_2_T;

typedef struct {
    FIELD ME_SAD_THD3 : 5;
    FIELD rsv_5 : 3;
    FIELD ME_SAD_THD4 : 5;
    FIELD rsv_13 : 19;
} CONF_SLK_SAD_3_T;

typedef union {
    typedef CONF_SLK_SAD_3_T reg_t;
    reg_t bits;
    MUINT32 val;
} ISP_HWME_CONF_SLK_SAD_3_T;

typedef struct {
    FIELD ME_FRM_LEV_HAR_THD : 4;
    FIELD ME_FRM_LEV_FMB_THD : 4;
    FIELD rsv_8 : 24;
} CONF_FRM_STAT1_T;

typedef union {
    typedef CONF_FRM_STAT1_T reg_t;
    reg_t bits;
    MUINT32 val;
} ISP_HWME_CONF_FRM_STAT1_T;

typedef struct {
    FIELD ME_FRM_LEV_MV_VAR_THD : 16;
    FIELD rsv_16 : 16;
} CONF_FRM_STAT2_T;

typedef union {
    typedef CONF_FRM_STAT2_T reg_t;
    reg_t bits;
    MUINT32 val;
} ISP_HWME_CONF_FRM_STAT2_T;

typedef struct {
    FIELD ME_MV_BLD_HAR_TH0 : 7;
    FIELD rsv_7 : 1;
    FIELD ME_MV_BLD_HAR_TH1 : 8;
    FIELD ME_MV_MIN_MVFLT_WT : 7;
    FIELD ME_MV_FLT_TB_SEL : 1;
    FIELD rsv_24 : 8;
} MV_FIL_T;

typedef union {
    typedef MV_FIL_T reg_t;
    reg_t bits;
    MUINT32 val;
} ISP_HWME_MV_FIL_T;

typedef struct {
    FIELD ME_MV_BLD_SLF_WT_00 : 6;
    FIELD rsv_6 : 2;
    FIELD ME_MV_BLD_SLF_WT_01 : 6;
    FIELD rsv_14 : 2;
    FIELD ME_MV_BLD_SLF_WT_02 : 6;
    FIELD rsv_22 : 2;
    FIELD ME_MV_BLD_SLF_WT_03 : 6;
    FIELD rsv_30 : 2;
} MV_BLD_SLF_WT_0_T;

typedef union {
    typedef MV_BLD_SLF_WT_0_T reg_t;
    reg_t bits;
    MUINT32 val;
} ISP_HWME_MV_BLD_SLF_WT_0_T;

typedef struct {
    FIELD ME_MV_BLD_SLF_WT_04 : 6;
    FIELD rsv_6 : 2;
    FIELD ME_MV_BLD_SLF_WT_05 : 6;
    FIELD rsv_14 : 2;
    FIELD ME_MV_BLD_SLF_WT_06 : 6;
    FIELD rsv_22 : 2;
    FIELD ME_MV_BLD_SLF_WT_07 : 6;
    FIELD rsv_30 : 2;
} MV_BLD_SLF_WT_1_T;

typedef union {
    typedef MV_BLD_SLF_WT_1_T reg_t;
    reg_t bits;
    MUINT32 val;
} ISP_HWME_MV_BLD_SLF_WT_1_T;

typedef struct {
    FIELD ME_MV_BLD_SLF_WT_08 : 6;
    FIELD rsv_6 : 26;
} MV_BLD_SLF_WT_2_T;

typedef union {
    typedef MV_BLD_SLF_WT_2_T reg_t;
    reg_t bits;
    MUINT32 val;
} ISP_HWME_MV_BLD_SLF_WT_2_T;

typedef struct {
    FIELD ME_TCY_SLOPE_0 : 8;
    FIELD ME_TCY_SLOPE_1 : 8;
    FIELD ME_TCY_SLOPE_2 : 8;
    FIELD ME_TCY_SLOPE_3 : 8;
} ME_TCY_SLOPE_CTRL1_T;

typedef union {
    typedef ME_TCY_SLOPE_CTRL1_T reg_t;
    reg_t bits;
    MUINT32 val;
} ISP_HWME_ME_TCY_SLOPE_CTRL1_T;

typedef struct {
    FIELD ME_TCY_SLOPE_4 : 8;
    FIELD ME_TCY_SLOPE_5 : 8;
    FIELD ME_TCY_SLOPE_6 : 8;
    FIELD ME_TCY_SLOPE_7 : 8;
} ME_TCY_SLOPE_CTRL2_T;

typedef union {
    typedef ME_TCY_SLOPE_CTRL2_T reg_t;
    reg_t bits;
    MUINT32 val;
} ISP_HWME_ME_TCY_SLOPE_CTRL2_T;

typedef struct {
    FIELD ME_TCY_SLOPE_8 : 8;
    FIELD ME_TCY_SLOPE_9 : 8;
    FIELD ME_TCY_SLOPE_A : 8;
    FIELD ME_TCY_SLOPE_B : 8;
} ME_TCY_SLOPE_CTRL3_T;

typedef union {
    typedef ME_TCY_SLOPE_CTRL3_T reg_t;
    reg_t bits;
    MUINT32 val;
} ISP_HWME_ME_TCY_SLOPE_CTRL3_T;

typedef struct {
    FIELD ME_TCY_SLOPE_C : 8;
    FIELD ME_TCY_SLOPE_D : 8;
    FIELD ME_TCY_SLOPE_E : 8;
    FIELD ME_TCY_SLOPE_F : 8;
} ME_TCY_SLOPE_CTRL4_T;

typedef union {
    typedef ME_TCY_SLOPE_CTRL4_T reg_t;
    reg_t bits;
    MUINT32 val;
} ISP_HWME_ME_TCY_SLOPE_CTRL4_T;

typedef struct {
    FIELD ME_LUMA_CMPS_FUNC : 2;
    FIELD rsv_2 : 2;
    FIELD ME_LUMA_CMPS_COR_QUARTER : 6;
    FIELD rsv_10 : 2;
    FIELD ME_LUMA_CMPS_WT_BIN_TH1 : 4;
    FIELD ME_LUMA_CMPS_WT_BIN_TH2 : 4;
    FIELD rsv_20 : 12;
} ME_LUMA_CMPS_CTRL_T;

typedef union {
    typedef ME_LUMA_CMPS_CTRL_T reg_t;
    reg_t bits;
    MUINT32 val;
} ISP_HWME_ME_LUMA_CMPS_CTRL_T;

typedef struct {
    FIELD ME_MV_SORT_EN : 1;
    FIELD rsv_1 : 3;
    FIELD ME_MV_CAND_NUM_UP : 4;
    FIELD ME_MV_MED_NZBLK_SEL : 2;
    FIELD rsv_10 : 2;
    FIELD ME_SAD2MVP_ANTINOISE_EN : 1;
    FIELD rsv_13 : 19;
} ME_CURR_BLK_CTRL_1_T;

typedef union {
    typedef ME_CURR_BLK_CTRL_1_T reg_t;
    reg_t bits;
    MUINT32 val;
} ISP_HWME_ME_CURR_BLK_CTRL_1_T;

typedef struct {
    FIELD ME_HARRIS_CORN_FORCE : 1;
    FIELD rsv_1 : 3;
    FIELD ME_FORCE_HARRIS_RESP_VALUE : 17;
    FIELD rsv_21 : 11;
} ME_CURR_BLK_CTRL_2_T;

typedef union {
    typedef ME_CURR_BLK_CTRL_2_T reg_t;
    reg_t bits;
    MUINT32 val;
} ISP_HWME_ME_CURR_BLK_CTRL_2_T;

typedef struct {
    FIELD ME_VARIANCE_FORCE : 1;
    FIELD rsv_1 : 3;
    FIELD ME_FORCE_VARIANCE_VALUE : 16;
    FIELD rsv_20 : 12;
} ME_CURR_BLK_CTRL_3_T;

typedef union {
    typedef ME_CURR_BLK_CTRL_3_T reg_t;
    reg_t bits;
    MUINT32 val;
} ISP_HWME_ME_CURR_BLK_CTRL_3_T;

typedef struct {
    FIELD ME_CORNER_LEVEL_FORCE : 1;
    FIELD rsv_1 : 3;
    FIELD ME_FORCE_CORNER_LEVEL_VALUE : 4;
    FIELD ME_STILL_REGION_FORCE : 1;
    FIELD rsv_9 : 3;
    FIELD ME_FORCE_STILRGN_FCTR_VALUE : 4;
    FIELD rsv_16 : 16;
} ME_CURR_BLK_CTRL_4_T;

typedef union {
    typedef ME_CURR_BLK_CTRL_4_T reg_t;
    reg_t bits;
    MUINT32 val;
} ISP_HWME_ME_CURR_BLK_CTRL_4_T;

typedef struct {
    FIELD ME_ZERO_CANDIDATE_EN : 1;
    FIELD ME_AVGE_CANDIDATE_EN : 1;
    FIELD ME_HIER_CANDIDATE_EN : 1;
    FIELD ME_MV_PNLTY_EN : 1;
    FIELD ME_ADAPTIVE_ZERO_PNLTY_EN : 1;
    FIELD ME_ADAPTIVE_AVGE_PNLTY_EN : 1;
    FIELD ME_ADAPTIVE_TEMP_PNLTY_EN : 1;
    FIELD ME_ADAPTIVE_RAND_PNLTY_EN : 1;
    FIELD ME_ADAPTIVE_HIER_PNLTY_EN : 1;
    FIELD rsv_9 : 23;
} ME_CURR_BLK_CANDIDATE_CTRL_T;

typedef union {
    typedef ME_CURR_BLK_CANDIDATE_CTRL_T reg_t;
    reg_t bits;
    MUINT32 val;
} ISP_HWME_ME_CURR_BLK_CANDIDATE_CTRL_T;

typedef struct {
    FIELD ME_COST_APL_THL_APPLY : 5;
    FIELD rsv_5 : 3;
    FIELD ME_COST_APL_STP_APPLY : 5;
    FIELD rsv_13 : 3;
    FIELD ME_COST_APL_THL_NAPPLY : 5;
    FIELD rsv_21 : 3;
    FIELD ME_COST_APL_STP_NAPPLY : 5;
    FIELD rsv_29 : 3;
} ME_CURR_BLK_COST_CTRL_1_T;

typedef union {
    typedef ME_CURR_BLK_COST_CTRL_1_T reg_t;
    reg_t bits;
    MUINT32 val;
} ISP_HWME_ME_CURR_BLK_COST_CTRL_1_T;

typedef struct {
    FIELD ME_COST_APL_APPLY_WT : 3;
    FIELD rsv_3 : 1;
    FIELD ME_SAD_BLENDING_FORCE_MODE : 1;
    FIELD rsv_5 : 3;
    FIELD ME_SAD_BLENDING_FORCE_WT : 4;
    FIELD rsv_12 : 20;
} ME_CURR_BLK_COST_CTRL_2_T;

typedef union {
    typedef ME_CURR_BLK_COST_CTRL_2_T reg_t;
    reg_t bits;
    MUINT32 val;
} ISP_HWME_ME_CURR_BLK_COST_CTRL_2_T;

typedef struct {
    FIELD ME_L0_COST_VAR_THL_SHIFT : 3;
    FIELD rsv_3 : 1;
    FIELD ME_L0_COST_VAR_THL : 5;
    FIELD rsv_9 : 3;
    FIELD ME_L0_COST_VAR_STP : 5;
    FIELD rsv_17 : 15;
} ME_L0_CURR_BLK_COST_CTRL_T;

typedef union {
    typedef ME_L0_CURR_BLK_COST_CTRL_T reg_t;
    reg_t bits;
    MUINT32 val;
} ISP_HWME_ME_L0_CURR_BLK_COST_CTRL_T;

typedef struct {
    FIELD ME_L0_VAR_COR_TH : 3;
    FIELD rsv_3 : 1;
    FIELD ME_L0_EDGE_PENLTY_TH : 6;
    FIELD rsv_10 : 2;
    FIELD ME_L0_SAD_COR_TH : 4;
    FIELD ME_L0_AC_SAD_COR_TH : 4;
    FIELD ME_L0_CENSUS_TH : 6;
    FIELD rsv_26 : 6;
} ME_L0_CURR_BLK_CTRL_1_T;

typedef union {
    typedef ME_L0_CURR_BLK_CTRL_1_T reg_t;
    reg_t bits;
    MUINT32 val;
} ISP_HWME_ME_L0_CURR_BLK_CTRL_1_T;

typedef struct {
    FIELD ME_L0_PNLTY_GAIN : 6;
    FIELD rsv_6 : 2;
    FIELD ME_L0_HARRIS_K : 8;
    FIELD ME_L0_ZERO_SAD_PENLTY : 8;
    FIELD rsv_24 : 8;
} ME_L0_CURR_BLK_CTRL_2_T;

typedef union {
    typedef ME_L0_CURR_BLK_CTRL_2_T reg_t;
    reg_t bits;
    MUINT32 val;
} ISP_HWME_ME_L0_CURR_BLK_CTRL_2_T;

typedef struct {
    FIELD ME_L0_RAND_SAD_PENLTY : 8;
    FIELD ME_L0_RND_GAIN : 3;
    FIELD rsv_11 : 1;
    FIELD ME_L0_RND_PENLTY_HARRIS_WT : 4;
    FIELD rsv_16 : 16;
} ME_L0_RAND_PNLTY_CTRL_T;

typedef union {
    typedef ME_L0_RAND_PNLTY_CTRL_T reg_t;
    reg_t bits;
    MUINT32 val;
} ISP_HWME_ME_L0_RAND_PNLTY_CTRL_T;

typedef struct {
    FIELD ME_L0_AVG_PENLTY_CTRL_DIST : 4;
    FIELD ME_L0_AVG_PENLTY_CTRL_FLAT : 2;
    FIELD rsv_6 : 2;
    FIELD ME_L0_AVG_1ST_PENLTY : 8;
    FIELD ME_L0_AVG_2ND_PENLTY : 8;
    FIELD rsv_24 : 8;
} ME_L0_AVG_PNLTY_CTRL_1_T;

typedef union {
    typedef ME_L0_AVG_PNLTY_CTRL_1_T reg_t;
    reg_t bits;
    MUINT32 val;
} ISP_HWME_ME_L0_AVG_PNLTY_CTRL_1_T;

typedef struct {
    FIELD ME_L0_TMPR_SAD_GAIN : 3;
    FIELD rsv_3 : 1;
    FIELD ME_L0_TMPR_SAD_PENLTY : 8;
    FIELD ME_L0_TMPR_2ND_PENLTY : 8;
    FIELD rsv_20 : 12;
} ME_L0_TMPR_PNLTY_CTRL_1_T;

typedef union {
    typedef ME_L0_TMPR_PNLTY_CTRL_1_T reg_t;
    reg_t bits;
    MUINT32 val;
} ISP_HWME_ME_L0_TMPR_PNLTY_CTRL_1_T;

typedef struct {
    FIELD ME_L0_HIER_SAD_PENLTY : 8;
    FIELD ME_L0_HIER_GAIN : 3;
    FIELD rsv_11 : 21;
} ME_L0_HIER_PNLTY_CTRL_T;

typedef union {
    typedef ME_L0_HIER_PNLTY_CTRL_T reg_t;
    reg_t bits;
    MUINT32 val;
} ISP_HWME_ME_L0_HIER_PNLTY_CTRL_T;

typedef struct {
    FIELD ME_L0_MVPNLTY_SEL : 3;
    FIELD rsv_3 : 1;
    FIELD ME_L0_MVPNLTY_CLIP_EN : 1;
    FIELD rsv_5 : 3;
    FIELD ME_L0_MVPNLTY_CLIP_TH : 6;
    FIELD rsv_14 : 18;
} ME_L0_MV_PNLTY_CTRL_T;

typedef union {
    typedef ME_L0_MV_PNLTY_CTRL_T reg_t;
    reg_t bits;
    MUINT32 val;
} ISP_HWME_ME_L0_MV_PNLTY_CTRL_T;

typedef struct {
    FIELD ME_L0_STIL_SAD_THL : 8;
    FIELD ME_L0_STIL_SAD_STP : 6;
    FIELD rsv_14 : 2;
    FIELD ME_L0_STIL_AC_SAD_THL : 8;
    FIELD ME_L0_STIL_AC_SAD_STP : 6;
    FIELD rsv_30 : 2;
} ME_L0_STILL_STRIP_CTRL_1_T;

typedef union {
    typedef ME_L0_STILL_STRIP_CTRL_1_T reg_t;
    reg_t bits;
    MUINT32 val;
} ISP_HWME_ME_L0_STILL_STRIP_CTRL_1_T;

typedef struct {
    FIELD ME_L0_STIL_HARRIS_TH : 12;
    FIELD ME_L0_STIL_EDGE_NOISE_TOL_RATIO : 8;
    FIELD ME_L0_STIL_EDGE_MAX_NOISE_TOL : 8;
    FIELD rsv_28 : 4;
} ME_L0_STILL_STRIP_CTRL_2_T;

typedef union {
    typedef ME_L0_STILL_STRIP_CTRL_2_T reg_t;
    reg_t bits;
    MUINT32 val;
} ISP_HWME_ME_L0_STILL_STRIP_CTRL_2_T;

typedef struct {
    FIELD ME_L0_STIL_CUR_HOR_EDGE_RATIO : 7;
    FIELD rsv_7 : 1;
    FIELD ME_L0_STIL_CUR_VER_EDGE_RATIO : 7;
    FIELD rsv_15 : 17;
} ME_L0_STILL_STRIP_CTRL_3_T;

typedef union {
    typedef ME_L0_STILL_STRIP_CTRL_3_T reg_t;
    reg_t bits;
    MUINT32 val;
} ISP_HWME_ME_L0_STILL_STRIP_CTRL_3_T;

typedef struct {
    FIELD ME_L0_RNDTBL_H1 : 6;
    FIELD rsv_6 : 2;
    FIELD ME_L0_RNDTBL_H2 : 6;
    FIELD rsv_14 : 2;
    FIELD ME_L0_RNDTBL_H3 : 6;
    FIELD rsv_22 : 2;
    FIELD ME_L0_RNDTBL_H4 : 6;
    FIELD rsv_30 : 2;
} ME_L0_RAND_HORZ_LUT_1_T;

typedef union {
    typedef ME_L0_RAND_HORZ_LUT_1_T reg_t;
    reg_t bits;
    MUINT32 val;
} ISP_HWME_ME_L0_RAND_HORZ_LUT_1_T;

typedef struct {
    FIELD ME_L0_RNDTBL_H5 : 6;
    FIELD rsv_6 : 26;
} ME_L0_RAND_HORZ_LUT_2_T;

typedef union {
    typedef ME_L0_RAND_HORZ_LUT_2_T reg_t;
    reg_t bits;
    MUINT32 val;
} ISP_HWME_ME_L0_RAND_HORZ_LUT_2_T;

typedef struct {
    FIELD ME_L0_RNDTBL_V1 : 6;
    FIELD rsv_6 : 2;
    FIELD ME_L0_RNDTBL_V2 : 6;
    FIELD rsv_14 : 2;
    FIELD ME_L0_RNDTBL_V3 : 6;
    FIELD rsv_22 : 2;
    FIELD ME_L0_RNDTBL_V4 : 6;
    FIELD rsv_30 : 2;
} ME_L0_RAND_VERT_LUT_1_T;

typedef union {
    typedef ME_L0_RAND_VERT_LUT_1_T reg_t;
    reg_t bits;
    MUINT32 val;
} ISP_HWME_ME_L0_RAND_VERT_LUT_1_T;

typedef struct {
    FIELD ME_L0_RNDTBL_V5 : 6;
    FIELD rsv_6 : 26;
} ME_L0_RAND_VERT_LUT_2_T;

typedef union {
    typedef ME_L0_RAND_VERT_LUT_2_T reg_t;
    reg_t bits;
    MUINT32 val;
} ISP_HWME_ME_L0_RAND_VERT_LUT_2_T;

typedef struct {
    FIELD ME_L0_VAR2CORNER_GAIN_LOG2 : 3;
    FIELD rsv_3 : 5;
    FIELD ME_L0_VAR2CORNER_LV7_TH : 8;
    FIELD ME_L0_VAR2CORNER_LV6_TH : 8;
    FIELD ME_L0_VAR2CORNER_LV5_TH : 8;
} ME_L0_VAR_TO_CORNER_LEVEL_CTRL1_T;

typedef union {
    typedef ME_L0_VAR_TO_CORNER_LEVEL_CTRL1_T reg_t;
    reg_t bits;
    MUINT32 val;
} ISP_HWME_ME_L0_VAR_TO_CORNER_LEVEL_CTRL1_T;

typedef struct {
    FIELD ME_L0_VAR2CORNER_LV4_TH : 8;
    FIELD ME_L0_VAR2CORNER_LV3_TH : 8;
    FIELD ME_L0_VAR2CORNER_LV2_TH : 8;
    FIELD ME_L0_VAR2CORNER_LV1_TH : 8;
} ME_L0_VAR_TO_CORNER_LEVEL_CTRL2_T;

typedef union {
    typedef ME_L0_VAR_TO_CORNER_LEVEL_CTRL2_T reg_t;
    reg_t bits;
    MUINT32 val;
} ISP_HWME_ME_L0_VAR_TO_CORNER_LEVEL_CTRL2_T;

typedef struct {
    FIELD ME_L0_HARRIS2CORNER_LV7_TH : 16;
    FIELD ME_L0_HARRIS2CORNER_LV6_TH : 16;
} ME_L0_HARRIS_TO_CORNER_LEVEL_CTRL1_T;

typedef union {
    typedef ME_L0_HARRIS_TO_CORNER_LEVEL_CTRL1_T reg_t;
    reg_t bits;
    MUINT32 val;
} ISP_HWME_ME_L0_HARRIS_TO_CORNER_LEVEL_CTRL1_T;

typedef struct {
    FIELD ME_L0_HARRIS2CORNER_LV5_TH : 16;
    FIELD ME_L0_HARRIS2CORNER_LV4_TH : 16;
} ME_L0_HARRIS_TO_CORNER_LEVEL_CTRL2_T;

typedef union {
    typedef ME_L0_HARRIS_TO_CORNER_LEVEL_CTRL2_T reg_t;
    reg_t bits;
    MUINT32 val;
} ISP_HWME_ME_L0_HARRIS_TO_CORNER_LEVEL_CTRL2_T;

typedef struct {
    FIELD ME_L0_HARRIS2CORNER_LV3_TH : 16;
    FIELD ME_L0_HARRIS2CORNER_LV2_TH : 16;
} ME_L0_HARRIS_TO_CORNER_LEVEL_CTRL3_T;

typedef union {
    typedef ME_L0_HARRIS_TO_CORNER_LEVEL_CTRL3_T reg_t;
    reg_t bits;
    MUINT32 val;
} ISP_HWME_ME_L0_HARRIS_TO_CORNER_LEVEL_CTRL3_T;

typedef struct {
    FIELD ME_L0_HARRIS2CORNER_LV1_TH : 16;
    FIELD rsv_16 : 16;
} ME_L0_HARRIS_TO_CORNER_LEVEL_CTRL4_T;

typedef union {
    typedef ME_L0_HARRIS_TO_CORNER_LEVEL_CTRL4_T reg_t;
    reg_t bits;
    MUINT32 val;
} ISP_HWME_ME_L0_HARRIS_TO_CORNER_LEVEL_CTRL4_T;

typedef struct {
    FIELD ME_L0_HARRIS2CORNER_EDGE_LV2_TH : 16;
    FIELD ME_L0_HARRIS2CORNER_EDGE_LV2_LV : 3;
    FIELD rsv_19 : 13;
} ME_L0_HARRIS_TO_CORNER_LEVEL_CTRL5_T;

typedef union {
    typedef ME_L0_HARRIS_TO_CORNER_LEVEL_CTRL5_T reg_t;
    reg_t bits;
    MUINT32 val;
} ISP_HWME_ME_L0_HARRIS_TO_CORNER_LEVEL_CTRL5_T;

typedef struct {
    FIELD ME_L0_HARRIS2CORNER_EDGE_LV1_TH : 16;
    FIELD ME_L0_HARRIS2CORNER_EDGE_LV1_LV : 3;
    FIELD rsv_19 : 13;
} ME_L0_HARRIS_TO_CORNER_LEVEL_CTRL6_T;

typedef union {
    typedef ME_L0_HARRIS_TO_CORNER_LEVEL_CTRL6_T reg_t;
    reg_t bits;
    MUINT32 val;
} ISP_HWME_ME_L0_HARRIS_TO_CORNER_LEVEL_CTRL6_T;

typedef struct {
    FIELD ME_L0_BLK_DENOISE_EN : 1;
    FIELD rsv_1 : 3;
    FIELD ME_L0_BLK_DENOISE_VAR_TCY_GAIN : 6;
    FIELD rsv_10 : 2;
    FIELD ME_L0_BLK_DENOISE_VAR_SLK_LOG2 : 3;
    FIELD rsv_15 : 1;
    FIELD ME_L0_BLK_DENOISE_VAR_SLK_0 : 8;
    FIELD ME_L0_BLK_DENOISE_VAR_SLK_64 : 8;
} ME_L0_DENOISE_CTRL1_T;

typedef union {
    typedef ME_L0_DENOISE_CTRL1_T reg_t;
    reg_t bits;
    MUINT32 val;
} ISP_HWME_ME_L0_DENOISE_CTRL1_T;

typedef struct {
    FIELD ME_L0_BLK_DENOISE_VAR_SLK_128 : 8;
    FIELD ME_L0_BLK_DENOISE_VAR_SLK_192 : 8;
    FIELD ME_L0_BLK_DENOISE_VAR_SLK_256 : 8;
    FIELD ME_L0_BLK_DENOISE_RESP_SLK_0 : 6;
    FIELD rsv_30 : 2;
} ME_L0_DENOISE_CTRL2_T;

typedef union {
    typedef ME_L0_DENOISE_CTRL2_T reg_t;
    reg_t bits;
    MUINT32 val;
} ISP_HWME_ME_L0_DENOISE_CTRL2_T;

typedef struct {
    FIELD ME_L0_BLK_DENOISE_RESP_SLK_32 : 6;
    FIELD rsv_6 : 2;
    FIELD ME_L0_BLK_DENOISE_RESP_SLK_64 : 6;
    FIELD rsv_14 : 2;
    FIELD ME_L0_BLK_DENOISE_RESP_SLK_96 : 6;
    FIELD rsv_22 : 2;
    FIELD ME_L0_BLK_DENOISE_RESP_SLK_128 : 6;
    FIELD rsv_30 : 2;
} ME_L0_DENOISE_CTRL3_T;

typedef union {
    typedef ME_L0_DENOISE_CTRL3_T reg_t;
    reg_t bits;
    MUINT32 val;
} ISP_HWME_ME_L0_DENOISE_CTRL3_T;

typedef struct {
    FIELD ME_L0_BLK_DENOISE_RESP_SLK_160 : 6;
    FIELD rsv_6 : 2;
    FIELD ME_L0_BLK_DENOISE_RESP_SLK_192 : 6;
    FIELD rsv_14 : 2;
    FIELD ME_L0_BLK_DENOISE_RESP_SLK_224 : 6;
    FIELD rsv_22 : 2;
    FIELD ME_L0_BLK_DENOISE_RESP_SLK_MAX : 6;
    FIELD rsv_30 : 2;
} ME_L0_DENOISE_CTRL4_T;

typedef union {
    typedef ME_L0_DENOISE_CTRL4_T reg_t;
    reg_t bits;
    MUINT32 val;
} ISP_HWME_ME_L0_DENOISE_CTRL4_T;

typedef struct {
    FIELD ME_L0_BLK_STILL_RGN_DENOISE_EN : 1;
    FIELD rsv_1 : 3;
    FIELD ME_L0_BLK_DENOISE_EDGE_MATCH_GAIN : 6;
    FIELD rsv_10 : 2;
    FIELD ME_L0_BLK_DENOISE_SAD_TCY_GAIN : 6;
    FIELD rsv_18 : 2;
    FIELD ME_L0_BLK_DENOISE_SAD_SLK_LOG2 : 3;
    FIELD rsv_23 : 9;
} ME_L0_DENOISE_CTRL5_T;

typedef union {
    typedef ME_L0_DENOISE_CTRL5_T reg_t;
    reg_t bits;
    MUINT32 val;
} ISP_HWME_ME_L0_DENOISE_CTRL5_T;

typedef struct {
    FIELD ME_L0_BLK_DENOISE_SAD_SLK_0 : 8;
    FIELD ME_L0_BLK_DENOISE_SAD_SLK_64 : 8;
    FIELD ME_L0_BLK_DENOISE_SAD_SLK_128 : 8;
    FIELD ME_L0_BLK_DENOISE_SAD_SLK_192 : 8;
} ME_L0_DENOISE_CTRL6_T;

typedef union {
    typedef ME_L0_DENOISE_CTRL6_T reg_t;
    reg_t bits;
    MUINT32 val;
} ISP_HWME_ME_L0_DENOISE_CTRL6_T;

typedef struct {
    FIELD ME_L0_BLK_DENOISE_SAD_SLK_256 : 8;
    FIELD ME_L0_BLK_DENOISE_AC_SAD_TCY_GAIN : 6;
    FIELD rsv_14 : 2;
    FIELD ME_L0_BLK_DENOISE_AC_SAD_SLK_LOG2 : 3;
    FIELD rsv_19 : 1;
    FIELD ME_L0_BLK_DENOISE_AC_SAD_SLK_0 : 8;
    FIELD rsv_28 : 4;
} ME_L0_DENOISE_CTRL7_T;

typedef union {
    typedef ME_L0_DENOISE_CTRL7_T reg_t;
    reg_t bits;
    MUINT32 val;
} ISP_HWME_ME_L0_DENOISE_CTRL7_T;

typedef struct {
    FIELD ME_L0_BLK_DENOISE_AC_SAD_SLK_64 : 8;
    FIELD ME_L0_BLK_DENOISE_AC_SAD_SLK_128 : 8;
    FIELD ME_L0_BLK_DENOISE_AC_SAD_SLK_192 : 8;
    FIELD ME_L0_BLK_DENOISE_AC_SAD_SLK_256 : 8;
} ME_L0_DENOISE_CTRL8_T;

typedef union {
    typedef ME_L0_DENOISE_CTRL8_T reg_t;
    reg_t bits;
    MUINT32 val;
} ISP_HWME_ME_L0_DENOISE_CTRL8_T;

typedef struct {
    FIELD ME_L0_MV_AVGCAND_DIFF_TH : 5;
    FIELD rsv_5 : 3;
    FIELD ME_L0_MV_RAND_X_GAIN : 2;
    FIELD rsv_10 : 2;
    FIELD ME_L0_MV_RAND_Y_GAIN : 2;
    FIELD rsv_14 : 18;
} ME_L0_PREPARE_MV_CTRL_T;

typedef union {
    typedef ME_L0_PREPARE_MV_CTRL_T reg_t;
    reg_t bits;
    MUINT32 val;
} ISP_HWME_ME_L0_PREPARE_MV_CTRL_T;

typedef struct {
    FIELD ME_L1_COST_VAR_THL_SHIFT : 3;
    FIELD rsv_3 : 1;
    FIELD ME_L1_COST_VAR_THL : 5;
    FIELD rsv_9 : 3;
    FIELD ME_L1_COST_VAR_STP : 5;
    FIELD rsv_17 : 15;
} ME_L1_CURR_BLK_COST_CTRL_T;

typedef union {
    typedef ME_L1_CURR_BLK_COST_CTRL_T reg_t;
    reg_t bits;
    MUINT32 val;
} ISP_HWME_ME_L1_CURR_BLK_COST_CTRL_T;

typedef struct {
    FIELD ME_L1_VAR_COR_TH : 3;
    FIELD rsv_3 : 1;
    FIELD ME_L1_EDGE_PENLTY_TH : 6;
    FIELD rsv_10 : 2;
    FIELD ME_L1_SAD_COR_TH : 4;
    FIELD ME_L1_AC_SAD_COR_TH : 4;
    FIELD ME_L1_CENSUS_TH : 6;
    FIELD rsv_26 : 6;
} ME_L1_CURR_BLK_CTRL_1_T;

typedef union {
    typedef ME_L1_CURR_BLK_CTRL_1_T reg_t;
    reg_t bits;
    MUINT32 val;
} ISP_HWME_ME_L1_CURR_BLK_CTRL_1_T;

typedef struct {
    FIELD ME_L1_PNLTY_GAIN : 6;
    FIELD rsv_6 : 2;
    FIELD ME_L1_HARRIS_K : 8;
    FIELD ME_L1_ZERO_SAD_PENLTY : 8;
    FIELD rsv_24 : 8;
} ME_L1_CURR_BLK_CTRL_2_T;

typedef union {
    typedef ME_L1_CURR_BLK_CTRL_2_T reg_t;
    reg_t bits;
    MUINT32 val;
} ISP_HWME_ME_L1_CURR_BLK_CTRL_2_T;

typedef struct {
    FIELD ME_L1_RAND_SAD_PENLTY : 8;
    FIELD rsv_8 : 8;
    FIELD ME_L1_RND_GAIN : 3;
    FIELD rsv_19 : 1;
    FIELD ME_L1_RND_PENLTY_HARRIS_WT : 4;
    FIELD rsv_24 : 8;
} ME_L1_RAND_PNLTY_CTRL_T;

typedef union {
    typedef ME_L1_RAND_PNLTY_CTRL_T reg_t;
    reg_t bits;
    MUINT32 val;
} ISP_HWME_ME_L1_RAND_PNLTY_CTRL_T;

typedef struct {
    FIELD ME_L1_AVG_PENLTY_CTRL_DIST : 4;
    FIELD ME_L1_AVG_PENLTY_CTRL_FLAT : 2;
    FIELD rsv_6 : 2;
    FIELD ME_L1_AVG_1ST_PENLTY : 8;
    FIELD ME_L1_AVG_2ND_PENLTY : 8;
    FIELD rsv_24 : 8;
} ME_L1_AVG_PNLTY_CTRL_1_T;

typedef union {
    typedef ME_L1_AVG_PNLTY_CTRL_1_T reg_t;
    reg_t bits;
    MUINT32 val;
} ISP_HWME_ME_L1_AVG_PNLTY_CTRL_1_T;

typedef struct {
    FIELD ME_L1_TMPR_SAD_GAIN : 3;
    FIELD rsv_3 : 5;
    FIELD ME_L1_TMPR_SAD_PENLTY : 8;
    FIELD ME_L1_TMPR_2ND_PENLTY : 8;
    FIELD rsv_24 : 8;
} ME_L1_TMPR_PNLTY_CTRL_1_T;

typedef union {
    typedef ME_L1_TMPR_PNLTY_CTRL_1_T reg_t;
    reg_t bits;
    MUINT32 val;
} ISP_HWME_ME_L1_TMPR_PNLTY_CTRL_1_T;

typedef struct {
    FIELD ME_L1_MVPNLTY_SEL : 3;
    FIELD rsv_3 : 1;
    FIELD ME_L1_MVPNLTY_CLIP_EN : 1;
    FIELD rsv_5 : 3;
    FIELD ME_L1_MVPNLTY_CLIP_TH : 6;
    FIELD rsv_14 : 18;
} ME_L1_MV_PNLTY_CTRL_T;

typedef union {
    typedef ME_L1_MV_PNLTY_CTRL_T reg_t;
    reg_t bits;
    MUINT32 val;
} ISP_HWME_ME_L1_MV_PNLTY_CTRL_T;

typedef struct {
    FIELD ME_L1_STIL_SAD_THL : 8;
    FIELD ME_L1_STIL_SAD_STP : 6;
    FIELD rsv_14 : 2;
    FIELD ME_L1_STIL_AC_SAD_THL : 8;
    FIELD ME_L1_STIL_AC_SAD_STP : 6;
    FIELD rsv_30 : 2;
} ME_L1_STILL_STRIP_CTRL_1_T;

typedef union {
    typedef ME_L1_STILL_STRIP_CTRL_1_T reg_t;
    reg_t bits;
    MUINT32 val;
} ISP_HWME_ME_L1_STILL_STRIP_CTRL_1_T;

typedef struct {
    FIELD ME_L1_STIL_HARRIS_TH : 12;
    FIELD ME_L1_STIL_EDGE_NOISE_TOL_RATIO : 8;
    FIELD ME_L1_STIL_EDGE_MAX_NOISE_TOL : 8;
    FIELD rsv_28 : 4;
} ME_L1_STILL_STRIP_CTRL_2_T;

typedef union {
    typedef ME_L1_STILL_STRIP_CTRL_2_T reg_t;
    reg_t bits;
    MUINT32 val;
} ISP_HWME_ME_L1_STILL_STRIP_CTRL_2_T;

typedef struct {
    FIELD ME_L1_STIL_CUR_HOR_EDGE_RATIO : 7;
    FIELD rsv_7 : 1;
    FIELD ME_L1_STIL_CUR_VER_EDGE_RATIO : 7;
    FIELD rsv_15 : 17;
} ME_L1_STILL_STRIP_CTRL_3_T;

typedef union {
    typedef ME_L1_STILL_STRIP_CTRL_3_T reg_t;
    reg_t bits;
    MUINT32 val;
} ISP_HWME_ME_L1_STILL_STRIP_CTRL_3_T;

typedef struct {
    FIELD ME_L1_RNDTBL_H1 : 6;
    FIELD rsv_6 : 2;
    FIELD ME_L1_RNDTBL_H2 : 6;
    FIELD rsv_14 : 2;
    FIELD ME_L1_RNDTBL_H3 : 6;
    FIELD rsv_22 : 2;
    FIELD ME_L1_RNDTBL_H4 : 6;
    FIELD rsv_30 : 2;
} ME_L1_RAND_HORZ_LUT_1_T;

typedef union {
    typedef ME_L1_RAND_HORZ_LUT_1_T reg_t;
    reg_t bits;
    MUINT32 val;
} ISP_HWME_ME_L1_RAND_HORZ_LUT_1_T;

typedef struct {
    FIELD ME_L1_RNDTBL_H5 : 6;
    FIELD rsv_6 : 26;
} ME_L1_RAND_HORZ_LUT_2_T;

typedef union {
    typedef ME_L1_RAND_HORZ_LUT_2_T reg_t;
    reg_t bits;
    MUINT32 val;
} ISP_HWME_ME_L1_RAND_HORZ_LUT_2_T;

typedef struct {
    FIELD ME_L1_RNDTBL_V1 : 6;
    FIELD rsv_6 : 2;
    FIELD ME_L1_RNDTBL_V2 : 6;
    FIELD rsv_14 : 2;
    FIELD ME_L1_RNDTBL_V3 : 6;
    FIELD rsv_22 : 2;
    FIELD ME_L1_RNDTBL_V4 : 6;
    FIELD rsv_30 : 2;
} ME_L1_RAND_VERT_LUT_1_T;

typedef union {
    typedef ME_L1_RAND_VERT_LUT_1_T reg_t;
    reg_t bits;
    MUINT32 val;
} ISP_HWME_ME_L1_RAND_VERT_LUT_1_T;

typedef struct {
    FIELD ME_L1_RNDTBL_V5 : 6;
    FIELD rsv_6 : 26;
} ME_L1_RAND_VERT_LUT_2_T;

typedef union {
    typedef ME_L1_RAND_VERT_LUT_2_T reg_t;
    reg_t bits;
    MUINT32 val;
} ISP_HWME_ME_L1_RAND_VERT_LUT_2_T;

typedef struct {
    FIELD ME_L1_VAR2CORNER_GAIN_LOG2 : 3;
    FIELD rsv_3 : 5;
    FIELD ME_L1_VAR2CORNER_LV7_TH : 8;
    FIELD ME_L1_VAR2CORNER_LV6_TH : 8;
    FIELD ME_L1_VAR2CORNER_LV5_TH : 8;
} ME_L1_VAR_TO_CORNER_LEVEL_CTRL1_T;

typedef union {
    typedef ME_L1_VAR_TO_CORNER_LEVEL_CTRL1_T reg_t;
    reg_t bits;
    MUINT32 val;
} ISP_HWME_ME_L1_VAR_TO_CORNER_LEVEL_CTRL1_T;

typedef struct {
    FIELD ME_L1_VAR2CORNER_LV4_TH : 8;
    FIELD ME_L1_VAR2CORNER_LV3_TH : 8;
    FIELD ME_L1_VAR2CORNER_LV2_TH : 8;
    FIELD ME_L1_VAR2CORNER_LV1_TH : 8;
} ME_L1_VAR_TO_CORNER_LEVEL_CTRL2_T;

typedef union {
    typedef ME_L1_VAR_TO_CORNER_LEVEL_CTRL2_T reg_t;
    reg_t bits;
    MUINT32 val;
} ISP_HWME_ME_L1_VAR_TO_CORNER_LEVEL_CTRL2_T;

typedef struct {
    FIELD ME_L1_HARRIS2CORNER_LV7_TH : 16;
    FIELD ME_L1_HARRIS2CORNER_LV6_TH : 16;
} ME_L1_HARRIS_TO_CORNER_LEVEL_CTRL1_T;

typedef union {
    typedef ME_L1_HARRIS_TO_CORNER_LEVEL_CTRL1_T reg_t;
    reg_t bits;
    MUINT32 val;
} ISP_HWME_ME_L1_HARRIS_TO_CORNER_LEVEL_CTRL1_T;

typedef struct {
    FIELD ME_L1_HARRIS2CORNER_LV5_TH : 16;
    FIELD ME_L1_HARRIS2CORNER_LV4_TH : 16;
} ME_L1_HARRIS_TO_CORNER_LEVEL_CTRL2_T;

typedef union {
    typedef ME_L1_HARRIS_TO_CORNER_LEVEL_CTRL2_T reg_t;
    reg_t bits;
    MUINT32 val;
} ISP_HWME_ME_L1_HARRIS_TO_CORNER_LEVEL_CTRL2_T;

typedef struct {
    FIELD ME_L1_HARRIS2CORNER_LV3_TH : 16;
    FIELD ME_L1_HARRIS2CORNER_LV2_TH : 16;
} ME_L1_HARRIS_TO_CORNER_LEVEL_CTRL3_T;

typedef union {
    typedef ME_L1_HARRIS_TO_CORNER_LEVEL_CTRL3_T reg_t;
    reg_t bits;
    MUINT32 val;
} ISP_HWME_ME_L1_HARRIS_TO_CORNER_LEVEL_CTRL3_T;

typedef struct {
    FIELD ME_L1_HARRIS2CORNER_LV1_TH : 16;
    FIELD rsv_16 : 16;
} ME_L1_HARRIS_TO_CORNER_LEVEL_CTRL4_T;

typedef union {
    typedef ME_L1_HARRIS_TO_CORNER_LEVEL_CTRL4_T reg_t;
    reg_t bits;
    MUINT32 val;
} ISP_HWME_ME_L1_HARRIS_TO_CORNER_LEVEL_CTRL4_T;

typedef struct {
    FIELD ME_L1_HARRIS2CORNER_EDGE_LV2_TH : 16;
    FIELD ME_L1_HARRIS2CORNER_EDGE_LV2_LV : 3;
    FIELD rsv_19 : 13;
} ME_L1_HARRIS_TO_CORNER_LEVEL_CTRL5_T;

typedef union {
    typedef ME_L1_HARRIS_TO_CORNER_LEVEL_CTRL5_T reg_t;
    reg_t bits;
    MUINT32 val;
} ISP_HWME_ME_L1_HARRIS_TO_CORNER_LEVEL_CTRL5_T;

typedef struct {
    FIELD ME_L1_HARRIS2CORNER_EDGE_LV1_TH : 16;
    FIELD ME_L1_HARRIS2CORNER_EDGE_LV1_LV : 3;
    FIELD rsv_19 : 13;
} ME_L1_HARRIS_TO_CORNER_LEVEL_CTRL6_T;

typedef union {
    typedef ME_L1_HARRIS_TO_CORNER_LEVEL_CTRL6_T reg_t;
    reg_t bits;
    MUINT32 val;
} ISP_HWME_ME_L1_HARRIS_TO_CORNER_LEVEL_CTRL6_T;

typedef struct {
    FIELD ME_L1_BLK_DENOISE_EN : 1;
    FIELD rsv_1 : 3;
    FIELD ME_L1_BLK_DENOISE_VAR_TCY_GAIN : 6;
    FIELD rsv_10 : 2;
    FIELD ME_L1_BLK_DENOISE_VAR_SLK_LOG2 : 3;
    FIELD rsv_15 : 1;
    FIELD ME_L1_BLK_DENOISE_VAR_SLK_0 : 8;
    FIELD ME_L1_BLK_DENOISE_VAR_SLK_64 : 8;
} ME_L1_DENOISE_CTRL1_T;

typedef union {
    typedef ME_L1_DENOISE_CTRL1_T reg_t;
    reg_t bits;
    MUINT32 val;
} ISP_HWME_ME_L1_DENOISE_CTRL1_T;

typedef struct {
    FIELD ME_L1_BLK_DENOISE_VAR_SLK_128 : 8;
    FIELD ME_L1_BLK_DENOISE_VAR_SLK_192 : 8;
    FIELD ME_L1_BLK_DENOISE_VAR_SLK_256 : 8;
    FIELD ME_L1_BLK_DENOISE_RESP_SLK_0 : 6;
    FIELD rsv_30 : 2;
} ME_L1_DENOISE_CTRL2_T;

typedef union {
    typedef ME_L1_DENOISE_CTRL2_T reg_t;
    reg_t bits;
    MUINT32 val;
} ISP_HWME_ME_L1_DENOISE_CTRL2_T;

typedef struct {
    FIELD ME_L1_BLK_DENOISE_RESP_SLK_32 : 6;
    FIELD rsv_6 : 2;
    FIELD ME_L1_BLK_DENOISE_RESP_SLK_64 : 6;
    FIELD rsv_14 : 2;
    FIELD ME_L1_BLK_DENOISE_RESP_SLK_96 : 6;
    FIELD rsv_22 : 2;
    FIELD ME_L1_BLK_DENOISE_RESP_SLK_128 : 6;
    FIELD rsv_30 : 2;
} ME_L1_DENOISE_CTRL3_T;

typedef union {
    typedef ME_L1_DENOISE_CTRL3_T reg_t;
    reg_t bits;
    MUINT32 val;
} ISP_HWME_ME_L1_DENOISE_CTRL3_T;

typedef struct {
    FIELD ME_L1_BLK_DENOISE_RESP_SLK_160 : 6;
    FIELD rsv_6 : 2;
    FIELD ME_L1_BLK_DENOISE_RESP_SLK_192 : 6;
    FIELD rsv_14 : 2;
    FIELD ME_L1_BLK_DENOISE_RESP_SLK_224 : 6;
    FIELD rsv_22 : 2;
    FIELD ME_L1_BLK_DENOISE_RESP_SLK_MAX : 6;
    FIELD rsv_30 : 2;
} ME_L1_DENOISE_CTRL4_T;

typedef union {
    typedef ME_L1_DENOISE_CTRL4_T reg_t;
    reg_t bits;
    MUINT32 val;
} ISP_HWME_ME_L1_DENOISE_CTRL4_T;

typedef struct {
    FIELD ME_L1_BLK_STILL_RGN_DENOISE_EN : 1;
    FIELD rsv_1 : 3;
    FIELD ME_L1_BLK_DENOISE_EDGE_MATCH_GAIN : 6;
    FIELD rsv_10 : 2;
    FIELD ME_L1_BLK_DENOISE_SAD_TCY_GAIN : 6;
    FIELD rsv_18 : 2;
    FIELD ME_L1_BLK_DENOISE_SAD_SLK_LOG2 : 3;
    FIELD rsv_23 : 9;
} ME_L1_DENOISE_CTRL5_T;

typedef union {
    typedef ME_L1_DENOISE_CTRL5_T reg_t;
    reg_t bits;
    MUINT32 val;
} ISP_HWME_ME_L1_DENOISE_CTRL5_T;

typedef struct {
    FIELD ME_L1_BLK_DENOISE_SAD_SLK_0 : 8;
    FIELD ME_L1_BLK_DENOISE_SAD_SLK_64 : 8;
    FIELD ME_L1_BLK_DENOISE_SAD_SLK_128 : 8;
    FIELD ME_L1_BLK_DENOISE_SAD_SLK_192 : 8;
} ME_L1_DENOISE_CTRL6_T;

typedef union {
    typedef ME_L1_DENOISE_CTRL6_T reg_t;
    reg_t bits;
    MUINT32 val;
} ISP_HWME_ME_L1_DENOISE_CTRL6_T;

typedef struct {
    FIELD ME_L1_BLK_DENOISE_SAD_SLK_256 : 8;
    FIELD ME_L1_BLK_DENOISE_AC_SAD_TCY_GAIN : 6;
    FIELD rsv_14 : 2;
    FIELD ME_L1_BLK_DENOISE_AC_SAD_SLK_LOG2 : 3;
    FIELD rsv_19 : 1;
    FIELD ME_L1_BLK_DENOISE_AC_SAD_SLK_0 : 8;
    FIELD rsv_28 : 4;
} ME_L1_DENOISE_CTRL7_T;

typedef union {
    typedef ME_L1_DENOISE_CTRL7_T reg_t;
    reg_t bits;
    MUINT32 val;
} ISP_HWME_ME_L1_DENOISE_CTRL7_T;

typedef struct {
    FIELD ME_L1_BLK_DENOISE_AC_SAD_SLK_64 : 8;
    FIELD ME_L1_BLK_DENOISE_AC_SAD_SLK_128 : 8;
    FIELD ME_L1_BLK_DENOISE_AC_SAD_SLK_192 : 8;
    FIELD ME_L1_BLK_DENOISE_AC_SAD_SLK_256 : 8;
} ME_L1_DENOISE_CTRL8_T;

typedef union {
    typedef ME_L1_DENOISE_CTRL8_T reg_t;
    reg_t bits;
    MUINT32 val;
} ISP_HWME_ME_L1_DENOISE_CTRL8_T;

typedef struct {
    FIELD ME_L1_MV_AVGCAND_DIFF_TH : 5;
    FIELD rsv_5 : 3;
    FIELD ME_L1_MV_RAND_X_GAIN : 2;
    FIELD rsv_10 : 2;
    FIELD ME_L1_MV_RAND_Y_GAIN : 2;
    FIELD rsv_14 : 18;
} ME_L1_PREPARE_MV_CTRL_T;

typedef union {
    typedef ME_L1_PREPARE_MV_CTRL_T reg_t;
    reg_t bits;
    MUINT32 val;
} ISP_HWME_ME_L1_PREPARE_MV_CTRL_T;

typedef struct {
    FIELD ME_L0_VER_SRCH_RNG : 5;
    FIELD rsv_5 : 3;
    FIELD ME_L0_HOR_SRCH_RNG : 7;
    FIELD rsv_15 : 1;
    FIELD ME_L1_VER_SRCH_RNG : 3;
    FIELD rsv_19 : 5;
    FIELD ME_L1_HOR_SRCH_RNG : 5;
    FIELD rsv_29 : 3;
} ME_SEARCH_RANGE_T;

typedef union {
    typedef ME_SEARCH_RANGE_T reg_t;
    reg_t bits;
    MUINT32 val;
} ISP_HWME_ME_SEARCH_RANGE_T;

typedef struct {
    FIELD ME_MVP_MMG_VER_SRCH_RNG : 5;
    FIELD rsv_5 : 3;
    FIELD ME_MVP_MMG_HOR_SRCH_RNG : 7;
    FIELD rsv_15 : 17;
} MVP_SEARCH_RANGE_T;

typedef union {
    typedef MVP_SEARCH_RANGE_T reg_t;
    reg_t bits;
    MUINT32 val;
} ISP_HWME_MVP_SEARCH_RANGE_T;

typedef struct {
    FIELD ME_L0_PROP_TEXTURE_BLK_CENSUS_TH0 : 7;
    FIELD rsv_7 : 1;
    FIELD ME_L0_PROP_TEXTURE_BLK_CENSUS_TH1 : 7;
    FIELD rsv_15 : 1;
    FIELD ME_L0_PROP_TEXTURE_BLK_CENSUS_TH2 : 7;
    FIELD rsv_23 : 1;
    FIELD ME_L0_PROP_TEXTURE_BLK_CENSUS_TH3 : 7;
    FIELD rsv_31 : 1;
} ME_L0_HISTOGRAM_MV_1_T;

typedef union {
    typedef ME_L0_HISTOGRAM_MV_1_T reg_t;
    reg_t bits;
    MUINT32 val;
} ISP_HWME_ME_L0_HISTOGRAM_MV_1_T;

typedef struct {
    FIELD ME_L0_PROP_TEXTURE_BLK_VAR_LEVEL : 3;
    FIELD rsv_3 : 1;
    FIELD ME_L0_PROP_FLAT_BLK_VAR_LEVEL : 3;
    FIELD rsv_7 : 1;
    FIELD ME_L0_PROP_HISTOGRAM_MV_MARGIN_X : 2;
    FIELD rsv_10 : 2;
    FIELD ME_L0_PROP_HISTOGRAM_MV_MARGIN_Y : 2;
    FIELD rsv_14 : 2;
    FIELD ME_L0_PROP_CONSTANT_PNLTY : 8;
    FIELD ME_L0_PROP_MV_PNLTY_LEVEL_SCALE : 3;
    FIELD rsv_27 : 5;
} ME_L0_HISTOGRAM_MV_2_T;

typedef union {
    typedef ME_L0_HISTOGRAM_MV_2_T reg_t;
    reg_t bits;
    MUINT32 val;
} ISP_HWME_ME_L0_HISTOGRAM_MV_2_T;

typedef struct {
    FIELD ME_L0_PROP_MV_PNLTY_SCALE0 : 8;
    FIELD ME_L0_PROP_MV_PNLTY_SCALE1 : 8;
    FIELD ME_L0_PROP_MV_PNLTY_SCALE2 : 8;
    FIELD ME_L0_PROP_MV_PNLTY_SCALE3 : 8;
} ME_L0_HISTOGRAM_MV_3_T;

typedef union {
    typedef ME_L0_HISTOGRAM_MV_3_T reg_t;
    reg_t bits;
    MUINT32 val;
} ISP_HWME_ME_L0_HISTOGRAM_MV_3_T;

typedef struct {
    FIELD ME_L0_PROP_MV_PNLTY_SCALE4 : 8;
    FIELD ME_L0_PROP_MV_PNLTY_SCALE5 : 8;
    FIELD ME_L0_PROP_MV_PNLTY_SCALE6 : 8;
    FIELD ME_L0_PROP_MV_PNLTY_SCALE7 : 8;
} ME_L0_HISTOGRAM_MV_4_T;

typedef union {
    typedef ME_L0_HISTOGRAM_MV_4_T reg_t;
    reg_t bits;
    MUINT32 val;
} ISP_HWME_ME_L0_HISTOGRAM_MV_4_T;

typedef struct {
    FIELD ME_L1_PROP_TEXTURE_BLK_CENSUS_TH0 : 7;
    FIELD rsv_7 : 1;
    FIELD ME_L1_PROP_TEXTURE_BLK_CENSUS_TH1 : 7;
    FIELD rsv_15 : 1;
    FIELD ME_L1_PROP_TEXTURE_BLK_CENSUS_TH2 : 7;
    FIELD rsv_23 : 1;
    FIELD ME_L1_PROP_TEXTURE_BLK_CENSUS_TH3 : 7;
    FIELD rsv_31 : 1;
} ME_L1_HISTOGRAM_MV_1_T;

typedef union {
    typedef ME_L1_HISTOGRAM_MV_1_T reg_t;
    reg_t bits;
    MUINT32 val;
} ISP_HWME_ME_L1_HISTOGRAM_MV_1_T;

typedef struct {
    FIELD ME_L1_PROP_TEXTURE_BLK_VAR_LEVEL : 3;
    FIELD rsv_3 : 1;
    FIELD ME_L1_PROP_FLAT_BLK_VAR_LEVEL : 3;
    FIELD rsv_7 : 1;
    FIELD ME_L1_PROP_HISTOGRAM_MV_MARGIN_X : 2;
    FIELD rsv_10 : 2;
    FIELD ME_L1_PROP_HISTOGRAM_MV_MARGIN_Y : 2;
    FIELD rsv_14 : 2;
    FIELD ME_L1_PROP_CONSTANT_PNLTY : 8;
    FIELD ME_L1_PROP_MV_PNLTY_LEVEL_SCALE : 3;
    FIELD rsv_27 : 5;
} ME_L1_HISTOGRAM_MV_2_T;

typedef union {
    typedef ME_L1_HISTOGRAM_MV_2_T reg_t;
    reg_t bits;
    MUINT32 val;
} ISP_HWME_ME_L1_HISTOGRAM_MV_2_T;

typedef struct {
    FIELD ME_L1_PROP_MV_PNLTY_SCALE0 : 8;
    FIELD ME_L1_PROP_MV_PNLTY_SCALE1 : 8;
    FIELD ME_L1_PROP_MV_PNLTY_SCALE2 : 8;
    FIELD ME_L1_PROP_MV_PNLTY_SCALE3 : 8;
} ME_L1_HISTOGRAM_MV_3_T;

typedef union {
    typedef ME_L1_HISTOGRAM_MV_3_T reg_t;
    reg_t bits;
    MUINT32 val;
} ISP_HWME_ME_L1_HISTOGRAM_MV_3_T;

typedef struct {
    FIELD ME_L1_PROP_MV_PNLTY_SCALE4 : 8;
    FIELD ME_L1_PROP_MV_PNLTY_SCALE5 : 8;
    FIELD ME_L1_PROP_MV_PNLTY_SCALE6 : 8;
    FIELD ME_L1_PROP_MV_PNLTY_SCALE7 : 8;
} ME_L1_HISTOGRAM_MV_4_T;

typedef union {
    typedef ME_L1_HISTOGRAM_MV_4_T reg_t;
    reg_t bits;
    MUINT32 val;
} ISP_HWME_ME_L1_HISTOGRAM_MV_4_T;

typedef struct {
    FIELD ME_PROP_MAX_S0_TEMP_WEIGHT : 4;
    FIELD ME_PROP_MAX_TEMP_WEIGHT : 4;
    FIELD ME_PROP_MAX_SPAT_WEIGHT : 4;
    FIELD ME_HIER_WEIGHT : 3;
    FIELD rsv_15 : 1;
    FIELD ME_ASSIST_WEIGHT : 3;
    FIELD rsv_19 : 1;
    FIELD ME_TEMP_WEIGHT : 3;
    FIELD rsv_23 : 1;
    FIELD ME_S0_TEMP_WEIGHT : 3;
    FIELD rsv_27 : 1;
    FIELD ME_NON_PROP_SPAT_WEIGHT : 3;
    FIELD rsv_31 : 1;
} ME_HISTOGRAM_MV_1_T;

typedef union {
    typedef ME_HISTOGRAM_MV_1_T reg_t;
    reg_t bits;
    MUINT32 val;
} ISP_HWME_ME_HISTOGRAM_MV_1_T;

typedef struct {
    FIELD ME_FLAT_BLK_SPAT_WEIGHT1 : 3;
    FIELD rsv_3 : 1;
    FIELD ME_FLAT_BLK_SPAT_WEIGHT2 : 3;
    FIELD rsv_7 : 1;
    FIELD ME_FLAT_BLK_SPAT_WEIGHT3 : 3;
    FIELD rsv_11 : 1;
    FIELD ME_FLAT_BLK_SPAT_WEIGHT4 : 3;
    FIELD rsv_15 : 1;
    FIELD ME_TEXTURE_BLK_SPAT_WEIGHT1 : 3;
    FIELD rsv_19 : 1;
    FIELD ME_TEXTURE_BLK_SPAT_WEIGHT2 : 3;
    FIELD rsv_23 : 1;
    FIELD ME_TEXTURE_BLK_SPAT_WEIGHT3 : 3;
    FIELD rsv_27 : 1;
    FIELD ME_TEXTURE_BLK_SPAT_WEIGHT4 : 3;
    FIELD rsv_31 : 1;
} ME_HISTOGRAM_MV_2_T;

typedef union {
    typedef ME_HISTOGRAM_MV_2_T reg_t;
    reg_t bits;
    MUINT32 val;
} ISP_HWME_ME_HISTOGRAM_MV_2_T;

typedef struct {
    FIELD ME_PROP_MV_PNLTY_WEIGHT_TH0 : 4;
    FIELD ME_PROP_MV_PNLTY_WEIGHT_TH1 : 4;
    FIELD ME_PROP_MV_PNLTY_WEIGHT_TH2 : 4;
    FIELD ME_PROP_MV_PNLTY_WEIGHT_TH3 : 4;
    FIELD ME_PROP_MV_PNLTY_WEIGHT_TH4 : 4;
    FIELD ME_PROP_MV_PNLTY_WEIGHT_TH5 : 4;
    FIELD ME_PROP_MV_PNLTY_WEIGHT_TH6 : 4;
    FIELD ME_PROP_MV_PNLTY_WEIGHT_TH7 : 4;
} ME_HISTOGRAM_MV_3_T;

typedef union {
    typedef ME_HISTOGRAM_MV_3_T reg_t;
    reg_t bits;
    MUINT32 val;
} ISP_HWME_ME_HISTOGRAM_MV_3_T;

typedef struct {
    FIELD ME_PROP_WEIGHT_NORMALIZE : 4;
    FIELD ME_PROP_HIER_CAND_USED : 1;
    FIELD rsv_5 : 3;
    FIELD ME_TEMP_WEIGHT_ADJUST_HIER : 1;
    FIELD rsv_9 : 3;
    FIELD ME_SPAT_WEIGHT_ADJUST_HIER : 1;
    FIELD rsv_13 : 3;
    FIELD ME_ADDITIONAL_WEIGHT_HIER : 3;
    FIELD rsv_19 : 1;
    FIELD ME_PROP_HIER_CAND_MARGIN_X : 3;
    FIELD rsv_23 : 1;
    FIELD ME_PROP_HIER_CAND_MARGIN_Y : 3;
    FIELD rsv_27 : 1;
    FIELD ME_PROP_NUM_HISTO_MV_USED : 3;
    FIELD rsv_31 : 1;
} ME_HISTOGRAM_MV_4_T;

typedef union {
    typedef ME_HISTOGRAM_MV_4_T reg_t;
    reg_t bits;
    MUINT32 val;
} ISP_HWME_ME_HISTOGRAM_MV_4_T;

typedef struct {
    FIELD ME_PROP_ASSIST_CAND_USED : 1;
    FIELD rsv_1 : 3;
    FIELD ME_TEMP_WEIGHT_ADJUST_MMG : 1;
    FIELD rsv_5 : 3;
    FIELD ME_SPAT_WEIGHT_ADJUST_MMG : 1;
    FIELD rsv_9 : 3;
    FIELD ME_ADDITIONAL_WEIGHT_MMG : 3;
    FIELD rsv_15 : 1;
    FIELD ME_ADDITIONAL_WEIGHT_SCALE1_MMG : 3;
    FIELD rsv_19 : 1;
    FIELD ME_ADDITIONAL_WEIGHT_SCALE2_MMG : 3;
    FIELD rsv_23 : 1;
    FIELD ME_ADDITIONAL_WEIGHT_SCALE3_MMG : 3;
    FIELD rsv_27 : 1;
    FIELD ME_HISTOGRAM_MV_EN : 1;
    FIELD rsv_29 : 3;
} ME_HISTOGRAM_MV_5_T;

typedef union {
    typedef ME_HISTOGRAM_MV_5_T reg_t;
    reg_t bits;
    MUINT32 val;
} ISP_HWME_ME_HISTOGRAM_MV_5_T;

typedef struct {
    FIELD ME_PROP_MMG_DISTANCE_MARGIN : 6;
    FIELD rsv_6 : 2;
    FIELD ME_PROP_DISTANCE_SCALE1_MMG : 6;
    FIELD rsv_14 : 2;
    FIELD ME_PROP_DISTANCE_SCALE2_MMG : 6;
    FIELD rsv_22 : 2;
    FIELD ME_PROP_DISTANCE_SCALE3_MMG : 6;
    FIELD rsv_30 : 2;
} ME_HISTOGRAM_MV_6_T;

typedef union {
    typedef ME_HISTOGRAM_MV_6_T reg_t;
    reg_t bits;
    MUINT32 val;
} ISP_HWME_ME_HISTOGRAM_MV_6_T;

typedef struct {
    FIELD  ME_L0_FORCE_MV_EN : 1;
    FIELD  ME_L0_FORCE_MV_MODE : 1;
    FIELD  rsv_2 : 2;
    FIELD  ME_L0_FORCE_MV_X : 11;
    FIELD  rsv_15 : 1;
    FIELD  ME_L0_FORCE_MV_Y : 9;
    FIELD  rsv_25 : 7;
} ME_FORCE_MV_1_T;

typedef union {
    typedef ME_FORCE_MV_1_T reg_t;
    reg_t   bits;
    MUINT32 val;
} ISP_HWME_ME_FORCE_MV_1_T;

typedef struct {
    FIELD  ME_L1_FORCE_MV_EN : 1;
    FIELD  ME_L1_FORCE_MV_MODE : 1;
    FIELD  rsv_2 : 2;
    FIELD  ME_L1_FORCE_MV_X : 9;
    FIELD  rsv_13 : 3;
    FIELD  ME_L1_FORCE_MV_Y : 7;
    FIELD  rsv_23 : 9;
} ME_FORCE_MV_2_T;

typedef union {
    typedef ME_FORCE_MV_2_T reg_t;
    reg_t   bits;
    MUINT32 val;
} ISP_HWME_ME_FORCE_MV_2_T;

typedef struct {
    FIELD ME_L0_SAD_SUM_DENOISE_EN : 1;
    FIELD ME_L0_AC_SAD_SUM_DENOISE_EN : 1;
    FIELD ME_L1_SAD_SUM_DENOISE_EN : 1;
    FIELD ME_L1_AC_SAD_SUM_DENOISE_EN : 1;
    FIELD rsv_4 : 28;
} ME_FRM_STAT_CTRL_T;

typedef union {
    typedef ME_FRM_STAT_CTRL_T reg_t;
    reg_t bits;
    MUINT32 val;
} ISP_HWME_ME_FRM_STAT_CTRL_T;

typedef struct {
    FIELD ME_APPLY_APL_OFFSET_RW : 1;
    FIELD rsv_1 : 31;
} HW2_APL_CTRL_T;

typedef union {
    typedef HW2_APL_CTRL_T reg_t;
    reg_t bits;
    MUINT32 val;
} ISP_HWME_HW2_APL_CTRL_T;

typedef struct {
    FIELD ME_FMB_RESP_THL_1 : 8;
    FIELD ME_FMB_RESP_THL_2 : 10;
    FIELD rsv_18 : 2;
    FIELD ME_FMB_DS16_WEIGHT : 4;
    FIELD ME_FMB_BLK_LVL_THL : 8;
} ME_FMB_PARAM0_T;

typedef union {
    typedef ME_FMB_PARAM0_T reg_t;
    reg_t bits;
    MUINT32 val;
} ISP_HWME_ME_FMB_PARAM0_T;

typedef struct {
    FIELD ME_FMB_CENSUS_OFST : 4;
    FIELD ME_FMB_CENSUS_THL : 4;
    FIELD ME_FMB_RESP_GAIN : 6;
    FIELD rsv_14 : 2;
    FIELD ME_FMB_RESP_SHIFT : 3;
    FIELD rsv_19 : 1;
    FIELD ME_FMB_HIER_EN : 1;
    FIELD rsv_21 : 11;
} ME_FMB_PARAM1_T;

typedef union {
    typedef ME_FMB_PARAM1_T reg_t;
    reg_t bits;
    MUINT32 val;
} ISP_HWME_ME_FMB_PARAM1_T;

typedef struct {
    FIELD ME_MV_CLUSTER_THD : 20;
    FIELD rsv_20 : 12;
} ME_MMG_MVCLUSTER_PARAM0_T;

typedef union {
    typedef ME_MMG_MVCLUSTER_PARAM0_T reg_t;
    reg_t bits;
    MUINT32 val;
} ISP_HWME_ME_MMG_MVCLUSTER_PARAM0_T;

typedef struct {
    FIELD ME_MV_CLUSTER_FMB_THD : 8;
    FIELD rsv_8 : 24;
} ME_MMG_MVCLUSTER_PARAM1_T;

typedef union {
    typedef ME_MMG_MVCLUSTER_PARAM1_T reg_t;
    reg_t bits;
    MUINT32 val;
} ISP_HWME_ME_MMG_MVCLUSTER_PARAM1_T;

typedef struct {
    FIELD ME_MMG_RGN_INLIER_RTO_00 : 9;
    FIELD rsv_9 : 7;
    FIELD ME_MMG_RGN_INLIER_RTO_01 : 9;
    FIELD rsv_25 : 7;
} ME_MMG_RGN00_T;

typedef union {
    typedef ME_MMG_RGN00_T reg_t;
    reg_t bits;
    MUINT32 val;
} ISP_HWME_ME_MMG_RGN00_T;

typedef struct {
    FIELD ME_MMG_RGN_INLIER_RTO_02 : 9;
    FIELD rsv_9 : 7;
    FIELD ME_MMG_RGN_INLIER_RTO_03 : 9;
    FIELD rsv_25 : 7;
} ME_MMG_RGN04_T;

typedef union {
    typedef ME_MMG_RGN04_T reg_t;
    reg_t bits;
    MUINT32 val;
} ISP_HWME_ME_MMG_RGN04_T;

typedef struct {
    FIELD ME_MMG_RGN_INLIER_RTO_04 : 9;
    FIELD rsv_9 : 7;
    FIELD ME_MMG_RGN_INLIER_RTO_05 : 9;
    FIELD rsv_25 : 7;
} ME_MMG_RGN08_T;

typedef union {
    typedef ME_MMG_RGN08_T reg_t;
    reg_t bits;
    MUINT32 val;
} ISP_HWME_ME_MMG_RGN08_T;

typedef struct {
    FIELD ME_MMG_RGN_INLIER_RTO_06 : 9;
    FIELD rsv_9 : 7;
    FIELD ME_MMG_RGN_INLIER_RTO_07 : 9;
    FIELD rsv_25 : 7;
} ME_MMG_RGN0C_T;

typedef union {
    typedef ME_MMG_RGN0C_T reg_t;
    reg_t bits;
    MUINT32 val;
} ISP_HWME_ME_MMG_RGN0C_T;

typedef struct {
    FIELD ME_MMG_RGN_INLIER_RTO_10 : 9;
    FIELD rsv_9 : 7;
    FIELD ME_MMG_RGN_INLIER_RTO_11 : 9;
    FIELD rsv_25 : 7;
} ME_MMG_RGN10_T;

typedef union {
    typedef ME_MMG_RGN10_T reg_t;
    reg_t bits;
    MUINT32 val;
} ISP_HWME_ME_MMG_RGN10_T;

typedef struct {
    FIELD ME_MMG_RGN_INLIER_RTO_12 : 9;
    FIELD rsv_9 : 7;
    FIELD ME_MMG_RGN_INLIER_RTO_13 : 9;
    FIELD rsv_25 : 7;
} ME_MMG_RGN14_T;

typedef union {
    typedef ME_MMG_RGN14_T reg_t;
    reg_t bits;
    MUINT32 val;
} ISP_HWME_ME_MMG_RGN14_T;

typedef struct {
    FIELD ME_MMG_RGN_INLIER_RTO_14 : 9;
    FIELD rsv_9 : 7;
    FIELD ME_MMG_RGN_INLIER_RTO_15 : 9;
    FIELD rsv_25 : 7;
} ME_MMG_RGN18_T;

typedef union {
    typedef ME_MMG_RGN18_T reg_t;
    reg_t bits;
    MUINT32 val;
} ISP_HWME_ME_MMG_RGN18_T;

typedef struct {
    FIELD ME_MMG_RGN_INLIER_RTO_16 : 9;
    FIELD rsv_9 : 7;
    FIELD ME_MMG_RGN_INLIER_RTO_17 : 9;
    FIELD rsv_25 : 7;
} ME_MMG_RGN1C_T;

typedef union {
    typedef ME_MMG_RGN1C_T reg_t;
    reg_t bits;
    MUINT32 val;
} ISP_HWME_ME_MMG_RGN1C_T;

typedef struct {
    FIELD ME_MMG_RGN_INLIER_RTO_20 : 9;
    FIELD rsv_9 : 7;
    FIELD ME_MMG_RGN_INLIER_RTO_21 : 9;
    FIELD rsv_25 : 7;
} ME_MMG_RGN20_T;

typedef union {
    typedef ME_MMG_RGN20_T reg_t;
    reg_t bits;
    MUINT32 val;
} ISP_HWME_ME_MMG_RGN20_T;

typedef struct {
    FIELD ME_MMG_RGN_INLIER_RTO_22 : 9;
    FIELD rsv_9 : 7;
    FIELD ME_MMG_RGN_INLIER_RTO_23 : 9;
    FIELD rsv_25 : 7;
} ME_MMG_RGN24_T;

typedef union {
    typedef ME_MMG_RGN24_T reg_t;
    reg_t bits;
    MUINT32 val;
} ISP_HWME_ME_MMG_RGN24_T;

typedef struct {
    FIELD ME_MMG_RGN_INLIER_RTO_24 : 9;
    FIELD rsv_9 : 7;
    FIELD ME_MMG_RGN_INLIER_RTO_25 : 9;
    FIELD rsv_25 : 7;
} ME_MMG_RGN28_T;

typedef union {
    typedef ME_MMG_RGN28_T reg_t;
    reg_t bits;
    MUINT32 val;
} ISP_HWME_ME_MMG_RGN28_T;

typedef struct {
    FIELD ME_MMG_RGN_INLIER_RTO_26 : 9;
    FIELD rsv_9 : 7;
    FIELD ME_MMG_RGN_INLIER_RTO_27 : 9;
    FIELD rsv_25 : 7;
} ME_MMG_RGN2C_T;

typedef union {
    typedef ME_MMG_RGN2C_T reg_t;
    reg_t bits;
    MUINT32 val;
} ISP_HWME_ME_MMG_RGN2C_T;

typedef struct {
    FIELD ME_MMG_RGN_INLIER_RTO_30 : 9;
    FIELD rsv_9 : 7;
    FIELD ME_MMG_RGN_INLIER_RTO_31 : 9;
    FIELD rsv_25 : 7;
} ME_MMG_RGN30_T;

typedef union {
    typedef ME_MMG_RGN30_T reg_t;
    reg_t bits;
    MUINT32 val;
} ISP_HWME_ME_MMG_RGN30_T;

typedef struct {
    FIELD ME_MMG_RGN_INLIER_RTO_32 : 9;
    FIELD rsv_9 : 7;
    FIELD ME_MMG_RGN_INLIER_RTO_33 : 9;
    FIELD rsv_25 : 7;
} ME_MMG_RGN34_T;

typedef union {
    typedef ME_MMG_RGN34_T reg_t;
    reg_t bits;
    MUINT32 val;
} ISP_HWME_ME_MMG_RGN34_T;

typedef struct {
    FIELD ME_MMG_RGN_INLIER_RTO_34 : 9;
    FIELD rsv_9 : 7;
    FIELD ME_MMG_RGN_INLIER_RTO_35 : 9;
    FIELD rsv_25 : 7;
} ME_MMG_RGN38_T;

typedef union {
    typedef ME_MMG_RGN38_T reg_t;
    reg_t bits;
    MUINT32 val;
} ISP_HWME_ME_MMG_RGN38_T;

typedef struct {
    FIELD ME_MMG_RGN_INLIER_RTO_36 : 9;
    FIELD rsv_9 : 7;
    FIELD ME_MMG_RGN_INLIER_RTO_37 : 9;
    FIELD rsv_25 : 7;
} ME_MMG_RGN3C_T;

typedef union {
    typedef ME_MMG_RGN3C_T reg_t;
    reg_t bits;
    MUINT32 val;
} ISP_HWME_ME_MMG_RGN3C_T;

typedef struct {
    FIELD ME_MMG_RGN_INLIER_RTO_40 : 9;
    FIELD rsv_9 : 7;
    FIELD ME_MMG_RGN_INLIER_RTO_41 : 9;
    FIELD rsv_25 : 7;
} ME_MMG_RGN40_T;

typedef union {
    typedef ME_MMG_RGN40_T reg_t;
    reg_t bits;
    MUINT32 val;
} ISP_HWME_ME_MMG_RGN40_T;

typedef struct {
    FIELD ME_MMG_RGN_INLIER_RTO_42 : 9;
    FIELD rsv_9 : 7;
    FIELD ME_MMG_RGN_INLIER_RTO_43 : 9;
    FIELD rsv_25 : 7;
} ME_MMG_RGN44_T;

typedef union {
    typedef ME_MMG_RGN44_T reg_t;
    reg_t bits;
    MUINT32 val;
} ISP_HWME_ME_MMG_RGN44_T;

typedef struct {
    FIELD ME_MMG_RGN_INLIER_RTO_44 : 9;
    FIELD rsv_9 : 7;
    FIELD ME_MMG_RGN_INLIER_RTO_45 : 9;
    FIELD rsv_25 : 7;
} ME_MMG_RGN48_T;

typedef union {
    typedef ME_MMG_RGN48_T reg_t;
    reg_t bits;
    MUINT32 val;
} ISP_HWME_ME_MMG_RGN48_T;

typedef struct {
    FIELD ME_MMG_RGN_INLIER_RTO_46 : 9;
    FIELD rsv_9 : 7;
    FIELD ME_MMG_RGN_INLIER_RTO_47 : 9;
    FIELD rsv_25 : 7;
} ME_MMG_RGN4C_T;

typedef union {
    typedef ME_MMG_RGN4C_T reg_t;
    reg_t bits;
    MUINT32 val;
} ISP_HWME_ME_MMG_RGN4C_T;

typedef struct {
    FIELD ME_MMG_RGN_INLIER_RTO_50 : 9;
    FIELD rsv_9 : 7;
    FIELD ME_MMG_RGN_INLIER_RTO_51 : 9;
    FIELD rsv_25 : 7;
} ME_MMG_RGN50_T;

typedef union {
    typedef ME_MMG_RGN50_T reg_t;
    reg_t bits;
    MUINT32 val;
} ISP_HWME_ME_MMG_RGN50_T;

typedef struct {
    FIELD ME_MMG_RGN_INLIER_RTO_52 : 9;
    FIELD rsv_9 : 7;
    FIELD ME_MMG_RGN_INLIER_RTO_53 : 9;
    FIELD rsv_25 : 7;
} ME_MMG_RGN54_T;

typedef union {
    typedef ME_MMG_RGN54_T reg_t;
    reg_t bits;
    MUINT32 val;
} ISP_HWME_ME_MMG_RGN54_T;

typedef struct {
    FIELD ME_MMG_RGN_INLIER_RTO_54 : 9;
    FIELD rsv_9 : 7;
    FIELD ME_MMG_RGN_INLIER_RTO_55 : 9;
    FIELD rsv_25 : 7;
} ME_MMG_RGN58_T;

typedef union {
    typedef ME_MMG_RGN58_T reg_t;
    reg_t bits;
    MUINT32 val;
} ISP_HWME_ME_MMG_RGN58_T;

typedef struct {
    FIELD ME_MMG_RGN_INLIER_RTO_56 : 9;
    FIELD rsv_9 : 7;
    FIELD ME_MMG_RGN_INLIER_RTO_57 : 9;
    FIELD rsv_25 : 7;
} ME_MMG_RGN5C_T;

typedef union {
    typedef ME_MMG_RGN5C_T reg_t;
    reg_t bits;
    MUINT32 val;
} ISP_HWME_ME_MMG_RGN5C_T;

typedef struct {
    MINT32 ME_MMG_MM_COEF0 : 32;
} ME_MMG_MODEL0_T;

typedef union {
    typedef ME_MMG_MODEL0_T reg_t;
    reg_t bits;
    MINT32 val;
} ISP_HWME_ME_MMG_MODEL0_T;

typedef struct {
    MINT32 ME_MMG_MM_COEF1 : 32;
} ME_MMG_MODEL1_T;

typedef union {
    typedef ME_MMG_MODEL1_T reg_t;
    reg_t bits;
    MINT32 val;
} ISP_HWME_ME_MMG_MODEL1_T;

typedef struct {
    MINT32 ME_MMG_MM_COEF2 : 32;
} ME_MMG_MODEL2_T;

typedef union {
    typedef ME_MMG_MODEL2_T reg_t;
    reg_t bits;
    MINT32 val;
} ISP_HWME_ME_MMG_MODEL2_T;

typedef struct {
    MINT32 ME_MMG_MM_COEF3 : 32;
} ME_MMG_MODEL3_T;

typedef union {
    typedef ME_MMG_MODEL3_T reg_t;
    reg_t bits;
    MINT32 val;
} ISP_HWME_ME_MMG_MODEL3_T;

typedef struct {
    MINT32 ME_MMG_MM_COEF4 : 32;
} ME_MMG_MODEL4_T;

typedef union {
    typedef ME_MMG_MODEL4_T reg_t;
    reg_t bits;
    MINT32 val;
} ISP_HWME_ME_MMG_MODEL4_T;

typedef struct {
    MINT32 ME_MMG_MM_COEF5 : 32;
} ME_MMG_MODEL5_T;

typedef union {
    typedef ME_MMG_MODEL5_T reg_t;
    reg_t bits;
    MINT32 val;
} ISP_HWME_ME_MMG_MODEL5_T;

typedef struct {
    MINT32 ME_MMG_MM_COEF6 : 32;
} ME_MMG_MODEL6_T;

typedef union {
    typedef ME_MMG_MODEL6_T reg_t;
    reg_t bits;
    MINT32 val;
} ISP_HWME_ME_MMG_MODEL6_T;

typedef struct {
    MINT32 ME_MMG_MM_COEF7 : 32;
} ME_MMG_MODEL7_T;

typedef union {
    typedef ME_MMG_MODEL7_T reg_t;
    reg_t bits;
    MINT32 val;
} ISP_HWME_ME_MMG_MODEL7_T;

typedef struct {
    FIELD ME_MMG_MM_GLB_CONF : 9;
    FIELD rsv_9 : 7;
    FIELD ME_MMG_MV_PNLTY_GAIN : 8;
    FIELD rsv_24 : 8;
} ME_MMG_RST0_T;

typedef union {
    typedef ME_MMG_RST0_T reg_t;
    reg_t bits;
    MUINT32 val;
} ISP_HWME_ME_MMG_RST0_T;

typedef struct {
    FIELD ME_MMG_GLB_CONF_THD : 9;
    FIELD rsv_9 : 7;
    FIELD ME_MMG_CAND_PNLTY : 9;
    FIELD rsv_25 : 7;
} ME_MMG_RST1_T;

typedef union {
    typedef ME_MMG_RST1_T reg_t;
    reg_t bits;
    MUINT32 val;
} ISP_HWME_ME_MMG_RST1_T;

typedef struct {
    FIELD ME_MMG_LCNF_OUTLIER_VAL : 9;
    FIELD rsv_9 : 7;
    FIELD ME_MMG_LCNF_FLAT_SCORE : 9;
    FIELD rsv_25 : 7;
} ME_MMG_LCNF_PARAM0_T;

typedef union {
    typedef ME_MMG_LCNF_PARAM0_T reg_t;
    reg_t bits;
    MUINT32 val;
} ISP_HWME_ME_MMG_LCNF_PARAM0_T;

typedef struct {
    FIELD rsv_0 : 16;
    FIELD ME_MMG_LCNF_OUTLIER_SCOREX0 : 9;
    FIELD rsv_25 : 7;
} ME_MMG_LCNF_PARAM1_T;

typedef union {
    typedef ME_MMG_LCNF_PARAM1_T reg_t;
    reg_t bits;
    MUINT32 val;
} ISP_HWME_ME_MMG_LCNF_PARAM1_T;

typedef struct {
    FIELD rsv_0 : 16;
    FIELD ME_MMG_LCNF_OUTLIER_SCOREY0 : 9;
    FIELD rsv_25 : 7;
} ME_MMG_LCNF_PARAM2_T;

typedef union {
    typedef ME_MMG_LCNF_PARAM2_T reg_t;
    reg_t bits;
    MUINT32 val;
} ISP_HWME_ME_MMG_LCNF_PARAM2_T;

typedef struct {
    FIELD rsv_0 : 16;
    FIELD ME_MMG_LCNF_INLIER_SCOREX0 : 9;
    FIELD rsv_25 : 7;
} ME_MMG_LCNF_PARAM3_T;

typedef union {
    typedef ME_MMG_LCNF_PARAM3_T reg_t;
    reg_t bits;
    MUINT32 val;
} ISP_HWME_ME_MMG_LCNF_PARAM3_T;

typedef struct {
    FIELD rsv_0 : 16;
    FIELD ME_MMG_LCNF_INLIER_SCOREY0 : 9;
    FIELD rsv_25 : 7;
} ME_MMG_LCNF_PARAM4_T;

typedef union {
    typedef ME_MMG_LCNF_PARAM4_T reg_t;
    reg_t bits;
    MUINT32 val;
} ISP_HWME_ME_MMG_LCNF_PARAM4_T;

typedef struct {
    FIELD ME_MMG_LCNF_B_X0 : 9;
    FIELD rsv_9 : 7;
    FIELD ME_MMG_LCNF_SLOPE_B : 10;
    FIELD rsv_26 : 6;
} ME_MMG_LCNF_PARAM5_T;

typedef union {
    typedef ME_MMG_LCNF_PARAM5_T reg_t;
    reg_t bits;
    MUINT32 val;
} ISP_HWME_ME_MMG_LCNF_PARAM5_T;

typedef struct {
    FIELD rsv_0 : 16;
    FIELD ME_MMG_LCNF_B_Y0 : 9;
    FIELD rsv_25 : 7;
} ME_MMG_LCNF_PARAM6_T;

typedef union {
    typedef ME_MMG_LCNF_PARAM6_T reg_t;
    reg_t bits;
    MUINT32 val;
} ISP_HWME_ME_MMG_LCNF_PARAM6_T;

typedef struct {
    FIELD ME_MMG_LCNF_C2_X0 : 9;
    FIELD rsv_9 : 7;
    FIELD ME_MMG_LCNF_C1_X0 : 9;
    FIELD rsv_25 : 7;
} ME_MMG_LCNF_PARAM7_T;

typedef union {
    typedef ME_MMG_LCNF_PARAM7_T reg_t;
    reg_t bits;
    MUINT32 val;
} ISP_HWME_ME_MMG_LCNF_PARAM7_T;

typedef struct {
    FIELD ME_MMG_LCNF_C1_Y0 : 9;
    FIELD rsv_9 : 7;
    FIELD ME_MMG_LCNF_SLOPE_C1 : 10;
    FIELD rsv_26 : 6;
} ME_MMG_LCNF_PARAM8_T;

typedef union {
    typedef ME_MMG_LCNF_PARAM8_T reg_t;
    reg_t bits;
    MUINT32 val;
} ISP_HWME_ME_MMG_LCNF_PARAM8_T;

typedef struct {
    FIELD ME_MMG_LCNF_SLOPE_C2 : 10;
    FIELD rsv_10 : 22;
} ME_MMG_LCNF_PARAM9_T;

typedef union {
    typedef ME_MMG_LCNF_PARAM9_T reg_t;
    reg_t bits;
    MUINT32 val;
} ISP_HWME_ME_MMG_LCNF_PARAM9_T;

typedef struct {
    FIELD rsv_0 : 16;
    FIELD ME_MMG_LCNF_C2_Y0 : 9;
    FIELD rsv_25 : 7;
} ME_MMG_LCNF_PARAM10_T;

typedef union {
    typedef ME_MMG_LCNF_PARAM10_T reg_t;
    reg_t bits;
    MUINT32 val;
} ISP_HWME_ME_MMG_LCNF_PARAM10_T;

typedef struct {
    FIELD ME_MMG_LCNF_SLOPE_D : 10;
    FIELD rsv_10 : 6;
    FIELD ME_MMG_LCNF_SLOPE_CSCORE : 10;
    FIELD rsv_26 : 6;
} ME_MMG_LCNF_PARAM11_T;

typedef union {
    typedef ME_MMG_LCNF_PARAM11_T reg_t;
    reg_t bits;
    MUINT32 val;
} ISP_HWME_ME_MMG_LCNF_PARAM11_T;

typedef struct {
    FIELD rsv_0 : 16;
    FIELD ME_MMG_LCNF_D_Y0 : 9;
    FIELD rsv_25 : 7;
} ME_MMG_LCNF_PARAM12_T;

typedef union {
    typedef ME_MMG_LCNF_PARAM12_T reg_t;
    reg_t bits;
    MUINT32 val;
} ISP_HWME_ME_MMG_LCNF_PARAM12_T;

typedef struct {
    FIELD ME_MMG_LCNF_SLOPE_DSCORE : 10;
    FIELD rsv_10 : 22;
} ME_MMG_LCNF_PARAM13_T;

typedef union {
    typedef ME_MMG_LCNF_PARAM13_T reg_t;
    reg_t bits;
    MUINT32 val;
} ISP_HWME_ME_MMG_LCNF_PARAM13_T;

typedef struct {
    FIELD rsv_0 : 24;
    FIELD ME_MMG_PNLTY_CLIP_GAIN : 5;
    FIELD rsv_29 : 3;
} ME_MMG_PARAM0_T;

typedef union {
    typedef ME_MMG_PARAM0_T reg_t;
    reg_t bits;
    MUINT32 val;
} ISP_HWME_ME_MMG_PARAM0_T;

typedef struct {
    FIELD ME_MMG_SLK_SLOPE : 5;
    FIELD rsv_5 : 3;
    FIELD ME_MMG_SLK_X0 : 8;
    FIELD rsv_16 : 16;
} ME_MMG_PARAM1_T;

typedef union {
    typedef ME_MMG_PARAM1_T reg_t;
    reg_t bits;
    MUINT32 val;
} ISP_HWME_ME_MMG_PARAM1_T;

typedef struct {
    FIELD ME_MMG_MATCH_MV_THD : 11;
    FIELD rsv_11 : 1;
    FIELD ME_MMG_MATCH_SAD_THD : 17;
    FIELD rsv_29 : 3;
} ME_MMG_PARAM2_T;

typedef union {
    typedef ME_MMG_PARAM2_T reg_t;
    reg_t bits;
    MUINT32 val;
} ISP_HWME_ME_MMG_PARAM2_T;

typedef struct {
    FIELD ME_MMG_CLUSTER_MV0_X : 11;
    FIELD rsv_11 : 5;
    FIELD ME_MMG_CLUSTER_MV0_Y : 9;
    FIELD rsv_25 : 7;
} ME_MMG_PARAM3_T;

typedef union {
    typedef ME_MMG_PARAM3_T reg_t;
    reg_t bits;
    MUINT32 val;
} ISP_HWME_ME_MMG_PARAM3_T;

typedef struct {
    FIELD ME_GMM_EN : 1;
    FIELD ME_GMM_TRANSLATION_BLEND_EN : 1;
    FIELD rsv_2 : 30;
} ME_GMM_PARAM0_T;

typedef union {
    typedef ME_GMM_PARAM0_T reg_t;
    reg_t bits;
    MUINT32 val;
} ISP_HWME_ME_GMM_PARAM0_T;

typedef struct {
    FIELD ME_GMM_TRANSLATION_MVX : 11;
    FIELD rsv_11 : 5;
    FIELD ME_GMM_TRANSLATION_MVY : 9;
    FIELD rsv_25 : 7;
} ME_GMM_PARAM1_T;

typedef union {
    typedef ME_GMM_PARAM1_T reg_t;
    reg_t bits;
    MUINT32 val;
} ISP_HWME_ME_GMM_PARAM1_T;

typedef struct {
    FIELD ME_GMM_TRANSLATION_BLEND_WEIGHT : 9;
    FIELD rsv_9 : 7;
    FIELD ME_GMM_BLENDING_WEIGHT : 9;
    FIELD rsv_25 : 7;
} ME_GMM_PARAM2_T;

typedef union {
    typedef ME_GMM_PARAM2_T reg_t;
    reg_t bits;
    MUINT32 val;
} ISP_HWME_ME_GMM_PARAM2_T;

typedef union {
    struct {
        ISP_HWME_TOP_T                me_top;
        ISP_HWME_CONF_CTRL_T          me_conf_ctrl;
        ISP_HWME_INK_CTRL_T           me_ink_ctrl;
        ISP_HWME_INK_MASK_T           me_ink_mask;
        ISP_HWME_INK_COLOR0_T         me_ink_color0;
        ISP_HWME_INK_COLOR1_T         me_ink_color1;
        ISP_HWME_INK_COLOR2_T         me_ink_color2;
        ISP_HWME_INK_COLOR3_T         me_ink_color3;
        ISP_HWME_INK_MV_0_T           me_ink_mv_0;
        ISP_HWME_INK_MV_1_T           me_ink_mv_1;
        ISP_HWME_CONF_MV_T            me_conf_mv;
        ISP_HWME_CONF_HARRIS_1_T      me_conf_harris_1;
        ISP_HWME_CONF_HARRIS_2_T      me_conf_harris_2;
        ISP_HWME_CONF_HARRIS_3_T      me_conf_harris_3;
        ISP_HWME_CONF_MV_BLK_EDGE_1_T me_conf_mv_blk_edge_1;
        ISP_HWME_CONF_MV_BLK_EDGE_2_T me_conf_mv_blk_edge_2;
        ISP_HWME_CONF_MV_BLK_EDGE_3_T me_conf_mv_blk_edge_3;
        ISP_HWME_CONF_MV_FIL_T        me_conf_mv_fil;
        ISP_HWME_CONF_SAD_T           me_conf_sad;
        ISP_HWME_CONF_PARAM1_T        me_conf_param1;
        ISP_HWME_CONF_PARAM2_T        me_conf_param2;
        ISP_HWME_CONF_SLK_SAD_1_T     me_conf_slk_sad_1;
        ISP_HWME_CONF_SLK_SAD_2_T     me_conf_slk_sad_2;
        ISP_HWME_CONF_SLK_SAD_3_T     me_conf_slk_sad_3;
        ISP_HWME_CONF_FRM_STAT1_T     me_conf_frm_stat1;
        ISP_HWME_CONF_FRM_STAT2_T     me_conf_frm_stat2;
        ISP_HWME_MV_FIL_T             me_mv_fil;
        ISP_HWME_MV_BLD_SLF_WT_0_T    me_mv_bld_slf_wt_0;
        ISP_HWME_MV_BLD_SLF_WT_1_T    me_mv_bld_slf_wt_1;
        ISP_HWME_MV_BLD_SLF_WT_2_T    me_mv_bld_slf_wt_2;
        ISP_HWME_ME_TCY_SLOPE_CTRL1_T me_me_tcy_slope_ctrl1;
        ISP_HWME_ME_TCY_SLOPE_CTRL2_T me_me_tcy_slope_ctrl2;
        ISP_HWME_ME_TCY_SLOPE_CTRL3_T me_me_tcy_slope_ctrl3;
        ISP_HWME_ME_TCY_SLOPE_CTRL4_T me_me_tcy_slope_ctrl4;
        ISP_HWME_ME_LUMA_CMPS_CTRL_T  me_me_luma_cmps_ctrl;
        ISP_HWME_ME_CURR_BLK_CTRL_1_T me_me_curr_blk_ctrl_1;
        ISP_HWME_ME_CURR_BLK_CTRL_2_T me_me_curr_blk_ctrl_2;
        ISP_HWME_ME_CURR_BLK_CTRL_3_T me_me_curr_blk_ctrl_3;
        ISP_HWME_ME_CURR_BLK_CTRL_4_T me_me_curr_blk_ctrl_4;
        ISP_HWME_ME_CURR_BLK_CANDIDATE_CTRL_T me_me_curr_blk_candidate_ctrl;
        ISP_HWME_ME_CURR_BLK_COST_CTRL_1_T  me_me_curr_blk_cost_ctrl_1;
        ISP_HWME_ME_CURR_BLK_COST_CTRL_2_T  me_me_curr_blk_cost_ctrl_2;
        ISP_HWME_ME_L0_CURR_BLK_COST_CTRL_T me_me_l0_curr_blk_cost_ctrl;
        ISP_HWME_ME_L0_CURR_BLK_CTRL_1_T    me_me_l0_curr_blk_ctrl_1;
        ISP_HWME_ME_L0_CURR_BLK_CTRL_2_T    me_me_l0_curr_blk_ctrl_2;
        ISP_HWME_ME_L0_RAND_PNLTY_CTRL_T    me_me_l0_rand_pnlty_ctrl;
        ISP_HWME_ME_L0_AVG_PNLTY_CTRL_1_T   me_me_l0_avg_pnlty_ctrl_1;
        ISP_HWME_ME_L0_TMPR_PNLTY_CTRL_1_T  me_me_l0_tmpr_pnlty_ctrl_1;
        ISP_HWME_ME_L0_HIER_PNLTY_CTRL_T    me_me_l0_hier_pnlty_ctrl;
        ISP_HWME_ME_L0_MV_PNLTY_CTRL_T      me_me_l0_mv_pnlty_ctrl;
        ISP_HWME_ME_L0_STILL_STRIP_CTRL_1_T me_me_l0_still_strip_ctrl_1;
        ISP_HWME_ME_L0_STILL_STRIP_CTRL_2_T me_me_l0_still_strip_ctrl_2;
        ISP_HWME_ME_L0_STILL_STRIP_CTRL_3_T me_me_l0_still_strip_ctrl_3;
        ISP_HWME_ME_L0_RAND_HORZ_LUT_1_T me_me_l0_rand_horz_lut_1;
        ISP_HWME_ME_L0_RAND_HORZ_LUT_2_T me_me_l0_rand_horz_lut_2;
        ISP_HWME_ME_L0_RAND_VERT_LUT_1_T me_me_l0_rand_vert_lut_1;
        ISP_HWME_ME_L0_RAND_VERT_LUT_2_T me_me_l0_rand_vert_lut_2;
        ISP_HWME_ME_L0_VAR_TO_CORNER_LEVEL_CTRL1_T
            me_me_l0_var_to_corner_level_ctrl1;
        ISP_HWME_ME_L0_VAR_TO_CORNER_LEVEL_CTRL2_T
            me_me_l0_var_to_corner_level_ctrl2;
        ISP_HWME_ME_L0_HARRIS_TO_CORNER_LEVEL_CTRL1_T
            me_me_l0_harris_to_corner_level_ctrl1;
        ISP_HWME_ME_L0_HARRIS_TO_CORNER_LEVEL_CTRL2_T
            me_me_l0_harris_to_corner_level_ctrl2;
        ISP_HWME_ME_L0_HARRIS_TO_CORNER_LEVEL_CTRL3_T
            me_me_l0_harris_to_corner_level_ctrl3;
        ISP_HWME_ME_L0_HARRIS_TO_CORNER_LEVEL_CTRL4_T
            me_me_l0_harris_to_corner_level_ctrl4;
        ISP_HWME_ME_L0_HARRIS_TO_CORNER_LEVEL_CTRL5_T
            me_me_l0_harris_to_corner_level_ctrl5;
        ISP_HWME_ME_L0_HARRIS_TO_CORNER_LEVEL_CTRL6_T
            me_me_l0_harris_to_corner_level_ctrl6;
        ISP_HWME_ME_L0_DENOISE_CTRL1_T me_me_l0_denoise_ctrl1;
        ISP_HWME_ME_L0_DENOISE_CTRL2_T me_me_l0_denoise_ctrl2;
        ISP_HWME_ME_L0_DENOISE_CTRL3_T me_me_l0_denoise_ctrl3;
        ISP_HWME_ME_L0_DENOISE_CTRL4_T me_me_l0_denoise_ctrl4;
        ISP_HWME_ME_L0_DENOISE_CTRL5_T me_me_l0_denoise_ctrl5;
        ISP_HWME_ME_L0_DENOISE_CTRL6_T me_me_l0_denoise_ctrl6;
        ISP_HWME_ME_L0_DENOISE_CTRL7_T me_me_l0_denoise_ctrl7;
        ISP_HWME_ME_L0_DENOISE_CTRL8_T me_me_l0_denoise_ctrl8;
        ISP_HWME_ME_L0_PREPARE_MV_CTRL_T me_me_l0_prepare_mv_ctrl;
        ISP_HWME_ME_L1_CURR_BLK_COST_CTRL_T me_me_l1_curr_blk_cost_ctrl;
        ISP_HWME_ME_L1_CURR_BLK_CTRL_1_T me_me_l1_curr_blk_ctrl_1;
        ISP_HWME_ME_L1_CURR_BLK_CTRL_2_T me_me_l1_curr_blk_ctrl_2;
        ISP_HWME_ME_L1_RAND_PNLTY_CTRL_T me_me_l1_rand_pnlty_ctrl;
        ISP_HWME_ME_L1_AVG_PNLTY_CTRL_1_T me_me_l1_avg_pnlty_ctrl_1;
        ISP_HWME_ME_L1_TMPR_PNLTY_CTRL_1_T me_me_l1_tmpr_pnlty_ctrl_1;
        ISP_HWME_ME_L1_MV_PNLTY_CTRL_T me_me_l1_mv_pnlty_ctrl;
        ISP_HWME_ME_L1_STILL_STRIP_CTRL_1_T me_me_l1_still_strip_ctrl_1;
        ISP_HWME_ME_L1_STILL_STRIP_CTRL_2_T me_me_l1_still_strip_ctrl_2;
        ISP_HWME_ME_L1_STILL_STRIP_CTRL_3_T me_me_l1_still_strip_ctrl_3;
        ISP_HWME_ME_L1_RAND_HORZ_LUT_1_T me_me_l1_rand_horz_lut_1;
        ISP_HWME_ME_L1_RAND_HORZ_LUT_2_T me_me_l1_rand_horz_lut_2;
        ISP_HWME_ME_L1_RAND_VERT_LUT_1_T me_me_l1_rand_vert_lut_1;
        ISP_HWME_ME_L1_RAND_VERT_LUT_2_T me_me_l1_rand_vert_lut_2;
        ISP_HWME_ME_L1_VAR_TO_CORNER_LEVEL_CTRL1_T
            me_me_l1_var_to_corner_level_ctrl1;
        ISP_HWME_ME_L1_VAR_TO_CORNER_LEVEL_CTRL2_T
            me_me_l1_var_to_corner_level_ctrl2;
        ISP_HWME_ME_L1_HARRIS_TO_CORNER_LEVEL_CTRL1_T
            me_me_l1_harris_to_corner_level_ctrl1;
        ISP_HWME_ME_L1_HARRIS_TO_CORNER_LEVEL_CTRL2_T
            me_me_l1_harris_to_corner_level_ctrl2;
        ISP_HWME_ME_L1_HARRIS_TO_CORNER_LEVEL_CTRL3_T
            me_me_l1_harris_to_corner_level_ctrl3;
        ISP_HWME_ME_L1_HARRIS_TO_CORNER_LEVEL_CTRL4_T
            me_me_l1_harris_to_corner_level_ctrl4;
        ISP_HWME_ME_L1_HARRIS_TO_CORNER_LEVEL_CTRL5_T
            me_me_l1_harris_to_corner_level_ctrl5;
        ISP_HWME_ME_L1_HARRIS_TO_CORNER_LEVEL_CTRL6_T
            me_me_l1_harris_to_corner_level_ctrl6;
        ISP_HWME_ME_L1_DENOISE_CTRL1_T me_me_l1_denoise_ctrl1;
        ISP_HWME_ME_L1_DENOISE_CTRL2_T me_me_l1_denoise_ctrl2;
        ISP_HWME_ME_L1_DENOISE_CTRL3_T me_me_l1_denoise_ctrl3;
        ISP_HWME_ME_L1_DENOISE_CTRL4_T me_me_l1_denoise_ctrl4;
        ISP_HWME_ME_L1_DENOISE_CTRL5_T me_me_l1_denoise_ctrl5;
        ISP_HWME_ME_L1_DENOISE_CTRL6_T me_me_l1_denoise_ctrl6;
        ISP_HWME_ME_L1_DENOISE_CTRL7_T me_me_l1_denoise_ctrl7;
        ISP_HWME_ME_L1_DENOISE_CTRL8_T me_me_l1_denoise_ctrl8;
        ISP_HWME_ME_L1_PREPARE_MV_CTRL_T me_me_l1_prepare_mv_ctrl;
        ISP_HWME_ME_SEARCH_RANGE_T me_me_search_range;
        ISP_HWME_MVP_SEARCH_RANGE_T me_mvp_search_range;
        ISP_HWME_ME_L0_HISTOGRAM_MV_1_T me_me_l0_histogram_mv_1;
        ISP_HWME_ME_L0_HISTOGRAM_MV_2_T me_me_l0_histogram_mv_2;
        ISP_HWME_ME_L0_HISTOGRAM_MV_3_T me_me_l0_histogram_mv_3;
        ISP_HWME_ME_L0_HISTOGRAM_MV_4_T me_me_l0_histogram_mv_4;
        ISP_HWME_ME_L1_HISTOGRAM_MV_1_T me_me_l1_histogram_mv_1;
        ISP_HWME_ME_L1_HISTOGRAM_MV_2_T me_me_l1_histogram_mv_2;
        ISP_HWME_ME_L1_HISTOGRAM_MV_3_T me_me_l1_histogram_mv_3;
        ISP_HWME_ME_L1_HISTOGRAM_MV_4_T me_me_l1_histogram_mv_4;
        ISP_HWME_ME_HISTOGRAM_MV_1_T me_me_histogram_mv_1;
        ISP_HWME_ME_HISTOGRAM_MV_2_T me_me_histogram_mv_2;
        ISP_HWME_ME_HISTOGRAM_MV_3_T me_me_histogram_mv_3;
        ISP_HWME_ME_HISTOGRAM_MV_4_T me_me_histogram_mv_4;
        ISP_HWME_ME_HISTOGRAM_MV_5_T me_me_histogram_mv_5;
        ISP_HWME_ME_HISTOGRAM_MV_6_T me_me_histogram_mv_6;
        ISP_HWME_ME_FORCE_MV_1_T      me_me_force_mv_1;
        ISP_HWME_ME_FORCE_MV_2_T      me_me_force_mv_2;
        ISP_HWME_ME_FRM_STAT_CTRL_T me_me_frm_stat_ctrl;
        ISP_HWME_HW2_APL_CTRL_T me_hw2_apl_ctrl;
        ISP_HWME_ME_FMB_PARAM0_T me_me_fmb_param0;
        ISP_HWME_ME_FMB_PARAM1_T me_me_fmb_param1;
        ISP_HWME_ME_MMG_MVCLUSTER_PARAM0_T me_me_mmg_mvcluster_param0;
        ISP_HWME_ME_MMG_MVCLUSTER_PARAM1_T me_me_mmg_mvcluster_param1;
        ISP_HWME_ME_MMG_RGN00_T me_me_mmg_rgn00;
        ISP_HWME_ME_MMG_RGN04_T me_me_mmg_rgn04;
        ISP_HWME_ME_MMG_RGN08_T me_me_mmg_rgn08;
        ISP_HWME_ME_MMG_RGN0C_T me_me_mmg_rgn0c;
        ISP_HWME_ME_MMG_RGN10_T me_me_mmg_rgn10;
        ISP_HWME_ME_MMG_RGN14_T me_me_mmg_rgn14;
        ISP_HWME_ME_MMG_RGN18_T me_me_mmg_rgn18;
        ISP_HWME_ME_MMG_RGN1C_T me_me_mmg_rgn1c;
        ISP_HWME_ME_MMG_RGN20_T me_me_mmg_rgn20;
        ISP_HWME_ME_MMG_RGN24_T me_me_mmg_rgn24;
        ISP_HWME_ME_MMG_RGN28_T me_me_mmg_rgn28;
        ISP_HWME_ME_MMG_RGN2C_T me_me_mmg_rgn2c;
        ISP_HWME_ME_MMG_RGN30_T me_me_mmg_rgn30;
        ISP_HWME_ME_MMG_RGN34_T me_me_mmg_rgn34;
        ISP_HWME_ME_MMG_RGN38_T me_me_mmg_rgn38;
        ISP_HWME_ME_MMG_RGN3C_T me_me_mmg_rgn3c;
        ISP_HWME_ME_MMG_RGN40_T me_me_mmg_rgn40;
        ISP_HWME_ME_MMG_RGN44_T me_me_mmg_rgn44;
        ISP_HWME_ME_MMG_RGN48_T me_me_mmg_rgn48;
        ISP_HWME_ME_MMG_RGN4C_T me_me_mmg_rgn4c;
        ISP_HWME_ME_MMG_RGN50_T me_me_mmg_rgn50;
        ISP_HWME_ME_MMG_RGN54_T me_me_mmg_rgn54;
        ISP_HWME_ME_MMG_RGN58_T me_me_mmg_rgn58;
        ISP_HWME_ME_MMG_RGN5C_T me_me_mmg_rgn5c;
        ISP_HWME_ME_MMG_MODEL0_T me_me_mmg_model0;
        ISP_HWME_ME_MMG_MODEL1_T me_me_mmg_model1;
        ISP_HWME_ME_MMG_MODEL2_T me_me_mmg_model2;
        ISP_HWME_ME_MMG_MODEL3_T me_me_mmg_model3;
        ISP_HWME_ME_MMG_MODEL4_T me_me_mmg_model4;
        ISP_HWME_ME_MMG_MODEL5_T me_me_mmg_model5;
        ISP_HWME_ME_MMG_MODEL6_T me_me_mmg_model6;
        ISP_HWME_ME_MMG_MODEL7_T me_me_mmg_model7;
        ISP_HWME_ME_MMG_RST0_T me_me_mmg_rst0;
        ISP_HWME_ME_MMG_RST1_T me_me_mmg_rst1;
        ISP_HWME_ME_MMG_LCNF_PARAM0_T me_me_mmg_lcnf_param0;
        ISP_HWME_ME_MMG_LCNF_PARAM1_T me_me_mmg_lcnf_param1;
        ISP_HWME_ME_MMG_LCNF_PARAM2_T me_me_mmg_lcnf_param2;
        ISP_HWME_ME_MMG_LCNF_PARAM3_T me_me_mmg_lcnf_param3;
        ISP_HWME_ME_MMG_LCNF_PARAM4_T me_me_mmg_lcnf_param4;
        ISP_HWME_ME_MMG_LCNF_PARAM5_T me_me_mmg_lcnf_param5;
        ISP_HWME_ME_MMG_LCNF_PARAM6_T me_me_mmg_lcnf_param6;
        ISP_HWME_ME_MMG_LCNF_PARAM7_T me_me_mmg_lcnf_param7;
        ISP_HWME_ME_MMG_LCNF_PARAM8_T me_me_mmg_lcnf_param8;
        ISP_HWME_ME_MMG_LCNF_PARAM9_T me_me_mmg_lcnf_param9;
        ISP_HWME_ME_MMG_LCNF_PARAM10_T me_me_mmg_lcnf_param10;
        ISP_HWME_ME_MMG_LCNF_PARAM11_T me_me_mmg_lcnf_param11;
        ISP_HWME_ME_MMG_LCNF_PARAM12_T me_me_mmg_lcnf_param12;
        ISP_HWME_ME_MMG_LCNF_PARAM13_T me_me_mmg_lcnf_param13;
        ISP_HWME_ME_MMG_PARAM0_T me_me_mmg_param0;
        ISP_HWME_ME_MMG_PARAM1_T me_me_mmg_param1;
        ISP_HWME_ME_MMG_PARAM2_T me_me_mmg_param2;
        ISP_HWME_ME_MMG_PARAM3_T me_me_mmg_param3;
        ISP_HWME_ME_GMM_PARAM0_T me_me_gmm_param0;
        ISP_HWME_ME_GMM_PARAM1_T me_me_gmm_param1;
        ISP_HWME_ME_GMM_PARAM2_T me_me_gmm_param2;
    };
    enum { COUNT = 184 };
    MUINT32 set[COUNT];
} ISP_HW_ME_T;

#endif  // AAA_ISPHAL_SRC_V2_0_ISP_INTERPOLATION_FW_ME_HW_ME_TUNING_H_
