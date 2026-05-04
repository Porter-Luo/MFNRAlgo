/* Copyright Statement:
 *
 * This software/firmware and related documentation ("MediaTek Software") are
 * protected under relevant copyright laws. The information contained herein
 * is confidential and proprietary to MediaTek Inc. and/or its licensors.
 * Without the prior written permission of MediaTek inc. and/or its licensors,
 * any reproduction, modification, use or disclosure of MediaTek Software,
 * and information contained herein, in whole or in part, shall be strictly prohibited.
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
 * THIRD PARTY FOR ANY WARRANTY CLAIM RELATING THERETO. RECEIVER EXPRESSLY ACKNOWLEDGES
 * THAT IT IS RECEIVER'S SOLE RESPONSIBILITY TO OBTAIN FROM ANY THIRD PARTY ALL PROPER LICENSES
 * CONTAINED IN MEDIATEK SOFTWARE. MEDIATEK SHALL ALSO NOT BE RESPONSIBLE FOR ANY MEDIATEK
 * SOFTWARE RELEASES MADE TO RECEIVER'S SPECIFICATION OR TO CONFORM TO A PARTICULAR
 * STANDARD OR OPEN FORUM. RECEIVER'S SOLE AND EXCLUSIVE REMEDY AND MEDIATEK'S ENTIRE AND
 * CUMULATIVE LIABILITY WITH RESPECT TO THE MEDIATEK SOFTWARE RELEASED HEREUNDER WILL BE,
 * AT MEDIATEK'S OPTION, TO REVISE OR REPLACE THE MEDIATEK SOFTWARE AT ISSUE,
 * OR REFUND ANY SOFTWARE LICENSE FEES OR SERVICE CHARGE PAID BY RECEIVER TO
 * MEDIATEK FOR SUCH MEDIATEK SOFTWARE AT ISSUE.
 *
 * The following software/firmware and/or related documentation ("MediaTek Software")
 * have been modified by MediaTek Inc. All revisions are subject to any receiver's
 * applicable license agreements with MediaTek Inc.
 */

/********************************************************************************************
 *     LEGAL DISCLAIMER
 *
 *     (Header of MediaTek Software/Firmware Release or Documentation)
 *
 *     BY OPENING OR USING THIS FILE, BUYER HEREBY UNEQUIVOCALLY ACKNOWLEDGES AND AGREES
 *     THAT THE SOFTWARE/FIRMWARE AND ITS DOCUMENTATIONS ("MEDIATEK SOFTWARE") RECEIVED
 *     FROM MEDIATEK AND/OR ITS REPRESENTATIVES ARE PROVIDED TO BUYER ON AN "AS-IS" BASIS
 *     ONLY. MEDIATEK EXPRESSLY DISCLAIMS ANY AND ALL WARRANTIES, EXPRESS OR IMPLIED,
 *     INCLUDING BUT NOT LIMITED TO THE IMPLIED WARRANTIES OF MERCHANTABILITY, FITNESS FOR
 *     A PARTICULAR PURPOSE OR NONINFRINGEMENT. NEITHER DOES MEDIATEK PROVIDE ANY WARRANTY
 *     WHATSOEVER WITH RESPECT TO THE SOFTWARE OF ANY THIRD PARTY WHICH MAY BE USED BY,
 *     INCORPORATED IN, OR SUPPLIED WITH THE MEDIATEK SOFTWARE, AND BUYER AGREES TO LOOK
 *     ONLY TO SUCH THIRD PARTY FOR ANY WARRANTY CLAIM RELATING THERETO. MEDIATEK SHALL ALSO
 *     NOT BE RESPONSIBLE FOR ANY MEDIATEK SOFTWARE RELEASES MADE TO BUYER'S SPECIFICATION
 *     OR TO CONFORM TO A PARTICULAR STANDARD OR OPEN FORUM.
 *
 *     BUYER'S SOLE AND EXCLUSIVE REMEDY AND MEDIATEK'S ENTIRE AND CUMULATIVE LIABILITY WITH
 *     RESPECT TO THE MEDIATEK SOFTWARE RELEASED HEREUNDER WILL BE, AT MEDIATEK'S OPTION,
TO REVISE OR REPLACE THE MEDIATEK SOFTWARE AT ISSUE, OR REFUND ANY SOFTWARE LICENSE
 *     FEES OR SERVICE CHARGE PAID BY BUYER TO MEDIATEK FOR SUCH MEDIATEK SOFTWARE AT ISSUE.
 *
 *     THE TRANSACTION CONTEMPLATED HEREUNDER SHALL BE CONSTRUED IN ACCORDANCE WITH THE LAWS
 *     OF THE STATE OF CALIFORNIA, USA, EXCLUDING ITS CONFLICT OF LAWS PRINCIPLES.
 ************************************************************************************************/

#ifndef HW_PDA_ISP7S_PDA_DATA_H_
#define HW_PDA_ISP7S_PDA_DATA_H_

#define PDAROIARRAYMAX 128
#define FIXROIARRAYMAX 36

// typedef unsigned int FIELD;
typedef unsigned int UINT32;

typedef volatile union _REG_PDA_CFG_0_ {
        volatile struct {
                unsigned int  PDA_WIDTH        :  16;
                unsigned int  PDA_HEIGHT       :  16;
        } Bits;
        UINT32 Raw;
} REG_PDA_CFG_0;

typedef volatile union _REG_PDA_CFG_1_ {
        volatile struct {
                unsigned int  PDA_EN           :  1;
                unsigned int  PDA_PR_XNUM      :  5;
                unsigned int  PDA_PR_YNUM      :  5;
                unsigned int  PDA_PAT_WIDTH    :  10;
                unsigned int  PDA_BIN_FCTR     :  2;
                unsigned int  PDA_RNG_ST       :  6;
                unsigned int  PDA_SHF_0        :  3;
        } Bits;
        UINT32 Raw;
} REG_PDA_CFG_1;

typedef volatile union _REG_PDA_CFG_2_ {
        volatile struct {
                unsigned int  PDA_SHF_1        :  3;
                unsigned int  PDA_SHF_2        :  3;
                unsigned int  PDA_RGN_NUM      :  7;
                unsigned int  PDA_TBL_STRIDE   :  16;
                unsigned int  rsv_29           :  3;
        } Bits;
        UINT32 Raw;
} REG_PDA_CFG_2;

typedef volatile union _REG_PDA_CFG_3_ {
        volatile struct {
                unsigned int  PDA_POS_L_0      :  9;
                unsigned int  PDA_POS_L_1      :  9;
                unsigned int  PDA_POS_L_2      :  9;
                unsigned int  rsv_27           :  5;
        } Bits;
        UINT32 Raw;
} REG_PDA_CFG_3;

typedef volatile union _REG_PDA_CFG_4_ {
        volatile struct {
                unsigned int  PDA_POS_L_3      :  9;
                unsigned int  PDA_POS_L_4      :  9;
                unsigned int  PDA_POS_L_5      :  9;
                unsigned int  rsv_27           :  5;
        } Bits;
        UINT32 Raw;
} REG_PDA_CFG_4;

typedef volatile union _REG_PDA_CFG_5_ {
        volatile struct {
                unsigned int  PDA_POS_L_6      :  9;
                unsigned int  PDA_POS_L_7      :  9;
                unsigned int  PDA_POS_L_8      :  9;
                unsigned int  rsv_27           :  5;
        } Bits;
        UINT32 Raw;
} REG_PDA_CFG_5;

typedef volatile union _REG_PDA_CFG_6_ {
        volatile struct {
                unsigned int  PDA_POS_L_9      :  9;
                unsigned int  PDA_POS_L_10     :  9;
                unsigned int  PDA_POS_L_11     :  9;
                unsigned int  rsv_27           :  5;
        } Bits;
        UINT32 Raw;
} REG_PDA_CFG_6;

typedef volatile union _REG_PDA_CFG_7_ {
        volatile struct {
                unsigned int  PDA_POS_L_12     :  9;
                unsigned int  PDA_POS_L_13     :  9;
                unsigned int  PDA_POS_L_14     :  9;
                unsigned int  rsv_27           :  5;
        } Bits;
        UINT32 Raw;
} REG_PDA_CFG_7;

typedef volatile union _REG_PDA_CFG_8_ {
        volatile struct {
                unsigned int  PDA_POS_L_15     :  9;
                unsigned int  PDA_POS_R_0      :  9;
                unsigned int  PDA_POS_R_1      :  9;
                unsigned int  rsv_27           :  5;
        } Bits;
        UINT32 Raw;
} REG_PDA_CFG_8;

typedef volatile union _REG_PDA_CFG_9_ {
        volatile struct {
                unsigned int  PDA_POS_R_2      :  9;
                unsigned int  PDA_POS_R_3      :  9;
                unsigned int  PDA_POS_R_4      :  9;
                unsigned int  rsv_27           :  5;
        } Bits;
        UINT32 Raw;
} REG_PDA_CFG_9;

typedef volatile union _REG_PDA_CFG_10_ {
        volatile struct {
                unsigned int  PDA_POS_R_5      :  9;
                unsigned int  PDA_POS_R_6      :  9;
                unsigned int  PDA_POS_R_7      :  9;
                unsigned int  rsv_27           :  5;
        } Bits;
        UINT32 Raw;
} REG_PDA_CFG_10;

typedef volatile union _REG_PDA_CFG_11_ {
        volatile struct {
                unsigned int  PDA_POS_R_8      :  9;
                unsigned int  PDA_POS_R_9      :  9;
                unsigned int  PDA_POS_R_10     :  9;
                unsigned int  rsv_27           :  5;
        } Bits;
        UINT32 Raw;
} REG_PDA_CFG_11;

typedef volatile union _REG_PDA_CFG_12_ {
        volatile struct {
                unsigned int  PDA_POS_R_11     :  9;
                unsigned int  PDA_POS_R_12     :  9;
                unsigned int  PDA_POS_R_13     :  9;
                unsigned int  rsv_27           :  5;
        } Bits;
        UINT32 Raw;
} REG_PDA_CFG_12;

typedef volatile union _REG_PDA_CFG_13_ {
        volatile struct {
                unsigned int  PDA_POS_R_14     :  9;
                unsigned int  PDA_POS_R_15     :  9;
                unsigned int  rsv_18           :  14;
        } Bits;
        UINT32 Raw;
} REG_PDA_CFG_13;

typedef volatile union _REG_PDA_CFG_254_ {
        volatile struct {
                unsigned int  PDA_RGN_IW_95    :  16;
                unsigned int  PDA_B_N          :  2;
                unsigned int  PDA_B_F0         :  5;
                unsigned int  PDA_B_F1         :  5;
                unsigned int  rsv_28           :  4;
        } Bits;
        UINT32 Raw;
} REG_PDA_CFG_254;

typedef volatile union _REG_PDA_CFG_255_ {
        volatile struct {
                unsigned int  PDA_B_F2         :  5;
                unsigned int  PDA_B_F3         :  5;
                unsigned int  rsv_10           :  22;
        } Bits;
        UINT32 Raw;
} REG_PDA_CFG_255;

typedef volatile struct _pda_a_reg_t_ {
    REG_PDA_CFG_0            PDA_CFG_0;
    REG_PDA_CFG_1            PDA_CFG_1;
    REG_PDA_CFG_2            PDA_CFG_2;
    REG_PDA_CFG_3            PDA_CFG_3;
    REG_PDA_CFG_4            PDA_CFG_4;
    REG_PDA_CFG_5            PDA_CFG_5;
    REG_PDA_CFG_6            PDA_CFG_6;
    REG_PDA_CFG_7            PDA_CFG_7;
    REG_PDA_CFG_8            PDA_CFG_8;
    REG_PDA_CFG_9            PDA_CFG_9;
    REG_PDA_CFG_10           PDA_CFG_10;
    REG_PDA_CFG_11           PDA_CFG_11;
    REG_PDA_CFG_12           PDA_CFG_12;
    REG_PDA_CFG_13           PDA_CFG_13;
    REG_PDA_CFG_254           PDA_CFG_254;
    REG_PDA_CFG_255           PDA_CFG_255;
} pda_a_reg_t;

typedef struct PDA_Init_Data {
    unsigned int Kversion;
} PDA_Init_Data;

// Datastructure for PDA
typedef struct PDA_Data_t {
    // flexible roi
    unsigned int rgn_x[PDAROIARRAYMAX];
    unsigned int rgn_y[PDAROIARRAYMAX];
    unsigned int rgn_h[PDAROIARRAYMAX];
    unsigned int rgn_w[PDAROIARRAYMAX];
    unsigned int rgn_iw[PDAROIARRAYMAX];

    unsigned int ROInumber;

    // fix roi
    unsigned int fix_rgn_x[FIXROIARRAYMAX];
    unsigned int fix_rgn_y[FIXROIARRAYMAX];
    unsigned int fix_rgn_h[FIXROIARRAYMAX];
    unsigned int fix_rgn_w[FIXROIARRAYMAX];
    unsigned int fix_rgn_iw[FIXROIARRAYMAX];

    unsigned int xnum[FIXROIARRAYMAX];
    unsigned int ynum[FIXROIARRAYMAX];
    unsigned int woverlap[FIXROIARRAYMAX];
    unsigned int hoverlap[FIXROIARRAYMAX];

    unsigned int nNumerousROI;

    // common data
    unsigned int ImageSize;
    unsigned int TableSize;
    unsigned int OutputSize;

    int FD_L_Image;
    int FD_R_Image;
    int FD_L_Table;
    int FD_R_Table;
    int FD_Output;

    pda_a_reg_t PDA_FrameSetting;

    unsigned int PDA_PDAI_P1_BASE_ADDR;
    unsigned int PDA_PDATI_P1_BASE_ADDR;
    unsigned int PDA_PDAI_P2_BASE_ADDR;
    unsigned int PDA_PDATI_P2_BASE_ADDR;
    unsigned int PDA_PDAO_P1_BASE_ADDR;

    int Status;
    unsigned int Timeout;
} PDA_Data_t;

#endif  // HW_PDA_ISP7S_PDA_DATA_H_
