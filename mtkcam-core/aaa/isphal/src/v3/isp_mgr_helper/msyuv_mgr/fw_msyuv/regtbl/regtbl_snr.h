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
 * MediaTek Inc. (C) 2022. All rights reserved.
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

#ifndef AAA_ISPHAL_SRC_V3_ISP_MGR_HELPER_MSYUV_MGR_FW_MSYUV_REGTBL_REGTBL_SNR_H_
#define AAA_ISPHAL_SRC_V3_ISP_MGR_HELPER_MSYUV_MGR_FW_MSYUV_REGTBL_REGTBL_SNR_H_

/*MAP(a, b, c, d, RegName                  , GroupName      ,
      SwClass, Type, DefVal, MinVal, MaxVal)*/
#define REGTBL_SNR(MAP, a, b, c, d) \
  MAP(a, b, c, d, TBL_PRC                  , CON1           , \
            1,    0,      0,      0,      1) \
  MAP(a, b, c, d, TABLE_EN                 , CON1           , \
            1,    0,      0,      0,      1) \
  MAP(a, b, c, d, TBL_BASE_STD             , CON1           , \
            1,    0,     16,      0,   1023) \
  MAP(a, b, c, d, Y_PFLT_IDX               , CON1           , \
            1,    0,      2,      0,      2) \
  MAP(a, b, c, d, SLK_LINK                 , CON1           , \
            1,    0,      1,      0,      1) \
  MAP(a, b, c, d, TNR_LINK                 , CON1           , \
            1,    0,      0,      0,      1) \
  MAP(a, b, c, d, Y_L3_OFF                 , CON1           , \
            1,    0,      1,      0,      1) \
  MAP(a, b, c, d, C_FLT_IDX                , CON1           , \
            1,    0,      1,      0,      1) \
  MAP(a, b, c, d, Y_FLT3_IDX               , CON1           , \
            1,    0,      3,      0,      4) \
  MAP(a, b, c, d, Y_FLT2_IDX               , CON1           , \
            1,    0,      2,      0,      2) \
  MAP(a, b, c, d, Y_FLT1_IDX               , CON1           , \
            1,    0,      0,      0,      1) \
  MAP(a, b, c, d, ENY                      , CON1           , \
            1,    0,      1,      0,      1) \
  MAP(a, b, c, d, ENC                      , CON1           , \
            1,    0,      1,      0,      1) \
  MAP(a, b, c, d, Y_SM_EDGE_STR            , SM_EDGE        , \
            1,    0,     48,      0,    255) \
  MAP(a, b, c, d, Y_SM_EDGE_SL             , SM_EDGE        , \
            1,    0,      3,      0,      8) \
  MAP(a, b, c, d, Y_SM_EDGE_TH             , SM_EDGE        , \
            1,    0,     32,      0,    255) \
  MAP(a, b, c, d, C_SM_EDGE_STR            , SM_EDGE        , \
            1,    0,      2,      0,      4) \
  MAP(a, b, c, d, C_SM_EDGE                , SM_EDGE        , \
            1,    0,      1,      0,      3) \
  MAP(a, b, c, d, Y_SM_EDGE                , SM_EDGE        , \
            1,    0,      3,      0,      7) \
  MAP(a, b, c, d, Y_NLM_EDGE_TH            , YNLM           , \
            1,    0,      4,      0,    255) \
  MAP(a, b, c, d, Y_NLM_EDGE_SL            , YNLM           , \
            1,    0,      8,      0,     63) \
  MAP(a, b, c, d, Y_NLM_ACT_TH             , YNLM           , \
            1,    0,     24,      0,    255) \
  MAP(a, b, c, d, Y_NLM_ACT_SL             , YNLM           , \
            1,    0,      8,      0,     63) \
  MAP(a, b, c, d, Y_IM_DECT_LV             , YIMP           , \
            1,    0,      4,      0,      7) \
  MAP(a, b, c, d, Y_IM_ACT_TH              , YIMP           , \
            1,    0,     16,      0,    255) \
  MAP(a, b, c, d, Y_IM_TH                  , YIMP           , \
            1,    0,    255,      0,    255) \
  MAP(a, b, c, d, Y_SLOPE_H_TH             , YAD2           , \
            1,    0,      0,      0,    255) \
  MAP(a, b, c, d, Y_SLOPE_V_TH             , YAD2           , \
            1,    0,      0,      0,    255) \
  MAP(a, b, c, d, Y_VERT_SIGMA             , YAD2           , \
            1,    0,      0,      0,    255) \
  MAP(a, b, c, d, Y_SLOPE_MODE             , YAD2           , \
            1,    0,      0,      0,      1) \
  MAP(a, b, c, d, Y_VERT_ACT_TH            , YAD2           , \
            1,    0,      7,      0,     31) \
  MAP(a, b, c, d, CEN_GAIN_HI_TH_LPF       , YAD1           , \
            1,    0,      1,      0,     16) \
  MAP(a, b, c, d, CEN_GAIN_LO_TH_LPF       , YAD1           , \
            1,    0,      1,      0,     16) \
  MAP(a, b, c, d, CEN_GAIN_HI_TH           , YAD1           , \
            1,    0,      1,      0,     16) \
  MAP(a, b, c, d, CEN_GAIN_LO_TH           , YAD1           , \
            1,    0,      1,      0,     16) \
  MAP(a, b, c, d, IPC_VAR_TH0              , IPC_VAR        , \
            1,    0,      0,      0,    255) \
  MAP(a, b, c, d, IPC_VAR_TH1              , IPC_VAR        , \
            1,    0,    128,      0,    255) \
  MAP(a, b, c, d, IPC_VAR_SL               , IPC_VAR        , \
            1,    0,      2,      0,     63) \
  MAP(a, b, c, d, IPC_EDGE_TH0             , IPC_EDGE       , \
            1,    0,      0,      0,    255) \
  MAP(a, b, c, d, IPC_EDGE_TH1             , IPC_EDGE       , \
            1,    0,    255,      0,    255) \
  MAP(a, b, c, d, IPC_EDGE_SL              , IPC_EDGE       , \
            1,    0,      8,      0,     63) \
  MAP(a, b, c, d, Y_CPX8                   , Y4LUT2         , \
            1,    0,    224,      0,    255) \
  MAP(a, b, c, d, Y_CPX7                   , Y4LUT2         , \
            1,    0,    192,      0,    255) \
  MAP(a, b, c, d, Y_CPX6                   , Y4LUT2         , \
            1,    0,    160,      0,    255) \
  MAP(a, b, c, d, Y_CPX5                   , Y4LUT2         , \
            1,    0,    128,      0,    255) \
  MAP(a, b, c, d, Y_CPX4                   , Y4LUT1         , \
            1,    0,     96,      0,    255) \
  MAP(a, b, c, d, Y_CPX3                   , Y4LUT1         , \
            1,    0,     64,      0,    255) \
  MAP(a, b, c, d, Y_CPX2                   , Y4LUT1         , \
            1,    0,     32,      0,    255) \
  MAP(a, b, c, d, Y_CPX1                   , Y4LUT1         , \
            1,    0,     16,      0,    255) \
  MAP(a, b, c, d, Y_SCALE_CPY8             , Y4LUT5         , \
            1,    0,     16,      0,     16) \
  MAP(a, b, c, d, Y_SCALE_CPY7             , Y4LUT4         , \
            1,    0,     16,      0,     16) \
  MAP(a, b, c, d, Y_SCALE_CPY6             , Y4LUT4         , \
            1,    0,     16,      0,     16) \
  MAP(a, b, c, d, Y_SCALE_CPY5             , Y4LUT4         , \
            1,    0,     16,      0,     16) \
  MAP(a, b, c, d, Y_SCALE_CPY4             , Y4LUT4         , \
            1,    0,     16,      0,     16) \
  MAP(a, b, c, d, Y_SCALE_CPY3             , Y4LUT3         , \
            1,    0,     16,      0,     16) \
  MAP(a, b, c, d, Y_SCALE_CPY2             , Y4LUT3         , \
            1,    0,     16,      0,     16) \
  MAP(a, b, c, d, Y_SCALE_CPY1             , Y4LUT3         , \
            1,    0,     16,      0,     16) \
  MAP(a, b, c, d, Y_SCALE_CPY0             , Y4LUT3         , \
            1,    0,     16,      0,     16) \
  MAP(a, b, c, d, Y_SCALE_SP8              , Y4LUT7         , \
            1,    0,      0,    -15,     15) \
  MAP(a, b, c, d, Y_SCALE_SP7              , Y4LUT7         , \
            1,    0,      0,    -15,     15) \
  MAP(a, b, c, d, Y_SCALE_SP6              , Y4LUT6         , \
            1,    0,      0,    -15,     15) \
  MAP(a, b, c, d, Y_SCALE_SP5              , Y4LUT6         , \
            1,    0,      0,    -15,     15) \
  MAP(a, b, c, d, Y_SCALE_SP4              , Y4LUT6         , \
            1,    0,      0,    -15,     15) \
  MAP(a, b, c, d, Y_SCALE_SP3              , Y4LUT6         , \
            1,    0,      0,    -15,     15) \
  MAP(a, b, c, d, Y_SCALE_SP2              , Y4LUT5         , \
            1,    0,      0,    -15,     15) \
  MAP(a, b, c, d, Y_SCALE_SP1              , Y4LUT5         , \
            1,    0,      0,    -15,     15) \
  MAP(a, b, c, d, Y_SCALE_SP0              , Y4LUT5         , \
            1,    0,      0,    -15,     15) \
  MAP(a, b, c, d, SLK_X3                   , SLK1           , \
            1,    0,    192,      0,    255) \
  MAP(a, b, c, d, SLK_X2                   , SLK1           , \
            1,    0,    128,      0,    255) \
  MAP(a, b, c, d, SLK_X1                   , SLK1           , \
            1,    0,     64,      0,    255) \
  MAP(a, b, c, d, SLK_GAIN3                , SLK2           , \
            1,    0,     28,      8,     63) \
  MAP(a, b, c, d, SLK_GAIN2                , SLK2           , \
            1,    0,     24,      8,     63) \
  MAP(a, b, c, d, SLK_GAIN1                , SLK2           , \
            1,    0,     20,      8,     63) \
  MAP(a, b, c, d, SLK_GAIN0                , SLK2           , \
            1,    0,     16,      8,     63) \
  MAP(a, b, c, d, SLK_SP3                  , SLK3           , \
            1,    0,      8,    -31,     31) \
  MAP(a, b, c, d, SLK_SP2                  , SLK3           , \
            1,    0,      8,    -31,     31) \
  MAP(a, b, c, d, SLK_SP1                  , SLK3           , \
            1,    0,      8,    -31,     31) \
  MAP(a, b, c, d, SLK_SP0                  , SLK3           , \
            1,    0,      8,    -31,     31) \
  MAP(a, b, c, d, SLK_C_GAIN               , SLK4           , \
            1,    0,      6,      4,     15) \
  MAP(a, b, c, d, STD_ADAPTIVE_L0          , STD1           , \
            1,    0,     63,      0,     63) \
  MAP(a, b, c, d, STD_ADAPTIVE_L1          , STD1           , \
            1,    0,     63,      0,     63) \
  MAP(a, b, c, d, STD_ADAPTIVE_L2          , STD1           , \
            1,    0,     63,      0,     63) \
  MAP(a, b, c, d, STD_ADAPTIVE_L3          , STD1           , \
            1,    0,     63,      0,     63) \
  MAP(a, b, c, d, STD_TO_AI_ACT_RATIO      , STD2           , \
            1,    0,     51,      0,    127) \
  MAP(a, b, c, d, STD_TO_ACT_RATIO         , STD2           , \
            1,    0,     51,      0,    127) \
  MAP(a, b, c, d, ACT_TO_STD_RATIO         , STD2           , \
            1,    0,     80,      0,    127) \
  MAP(a, b, c, d, ACT_DIF_LO_TH            , ACT1           , \
            1,    0,     16,      0,     31) \
  MAP(a, b, c, d, ACT_DIF_GAIN             , ACT1           , \
            1,    0,      4,     -8,      7) \
  MAP(a, b, c, d, ACT_DIF_HI_TH            , ACT1           , \
            1,    0,     16,      0,     31) \
  MAP(a, b, c, d, Y_ACT_BLD                , ACT1           , \
            1,    0,      0,      0,     32) \
  MAP(a, b, c, d, Y_ACT_CEN_TH             , ACT2           , \
            1,    0,     32,      0,     32) \
  MAP(a, b, c, d, Y_ACT_CEN_GAIN           , ACT2           , \
            1,    0,      0,      0,     63) \
  MAP(a, b, c, d, Y_ACT_CEN_OFT            , ACT2           , \
            1,    0,     32,      0,     32) \
  MAP(a, b, c, d, Y_L0_STD                 , STDCON1        , \
            1,    0,      8,      0,   2047) \
  MAP(a, b, c, d, Y_L1_STD                 , STDCON1        , \
            1,    0,      8,      0,   2047) \
  MAP(a, b, c, d, Y_L2_STD                 , STDCON2        , \
            1,    0,      1,      0,   2047) \
  MAP(a, b, c, d, Y_L3_STD                 , STDCON2        , \
            1,    0,      2,      0,   2047) \
  MAP(a, b, c, d, C_STD                    , STDCON3        , \
            1,    0,      8,      0,   2047) \
  MAP(a, b, c, d, C_REF_Y_STD              , STDCON3        , \
            1,    0,      8,      0,   2047) \
  MAP(a, b, c, d, C_REF_Y_EDGE_STD         , STDCON4        , \
            1,    0,     32,      0,   2047) \
  MAP(a, b, c, d, Y_STD_V_GAIN             , STDCON4        , \
            1,    0,      9,      0,     15) \
  MAP(a, b, c, d, C_STD_V_GAIN             , STDCON4        , \
            1,    0,      9,      0,     15) \
  MAP(a, b, c, d, FLT_RNG_ACC              , STDCON4        , \
            1,    0,     11,      0,     15) \
  MAP(a, b, c, d, FLT_RNG1                 , STDCON5        , \
            1,    0,   1058,      0,   8191) \
  MAP(a, b, c, d, FLT_RNG2                 , STDCON5        , \
            1,    0,   1985,      0,   8191) \
  MAP(a, b, c, d, FLT_RNG3                 , STDCON6        , \
            1,    0,   2868,      0,   8191) \
  MAP(a, b, c, d, FLT_RNG4                 , STDCON6        , \
            1,    0,   4176,      0,   8191) \
  MAP(a, b, c, d, C_ALPHA_TH1              , CATH           , \
            1,    0,      8,      0,     63) \
  MAP(a, b, c, d, C_ALPHA_TH2              , CATH           , \
            1,    0,     12,      0,     63) \
  MAP(a, b, c, d, C_ALPHA_TH3              , CATH           , \
            1,    0,     16,      0,     63) \
  MAP(a, b, c, d, C_ALPHA_TH4              , CATH           , \
            1,    0,     20,      0,     63) \
  MAP(a, b, c, d, Y_L3_RNG_RAT_SL          , YLVL0          , \
            1,    0,      4,      0,      5) \
  MAP(a, b, c, d, Y_L2_RNG_RAT_SL          , YLVL0          , \
            1,    0,      4,      0,      5) \
  MAP(a, b, c, d, Y_L1_RNG_RAT_SL          , YLVL0          , \
            1,    0,      4,      0,      5) \
  MAP(a, b, c, d, Y_L3_RNG_RAT_TH          , YLVL0          , \
            1,    0,     12,      0,     15) \
  MAP(a, b, c, d, Y_L2_RNG_RAT_TH          , YLVL0          , \
            1,    0,     12,      0,     15) \
  MAP(a, b, c, d, Y_L1_RNG_RAT_TH          , YLVL0          , \
            1,    0,     12,      0,     15) \
  MAP(a, b, c, d, Y_L3_HF_W                , YLVL1          , \
            1,    0,     16,      0,     63) \
  MAP(a, b, c, d, Y_L2_HF_W                , YLVL1          , \
            1,    0,     16,      0,     63) \
  MAP(a, b, c, d, Y_L1_HF_W                , YLVL1          , \
            1,    0,      5,      0,     63) \
  MAP(a, b, c, d, Y_L0_HF_W                , YLVL1          , \
            1,    0,     10,      0,     63) \
  MAP(a, b, c, d, Y_HF_BAL_STR             , HF_COR         , \
            1,    0,     32,      0,     32) \
  MAP(a, b, c, d, Y_HF_BAL_MODE            , HF_COR         , \
            1,    0,      1,      0,      2) \
  MAP(a, b, c, d, Y_HF_CLIP                , HF_COR         , \
            1,    0,    255,      0,    255) \
  MAP(a, b, c, d, C_HF_BAL_STR             , HF_COR         , \
            1,    0,     32,      0,     32) \
  MAP(a, b, c, d, Y_HF_CORE_SL             , HF_COR         , \
            1,    0,      2,      0,      3) \
  MAP(a, b, c, d, Y_HF_CORE_TH             , HF_COR         , \
            1,    0,      0,      0,    255) \
  MAP(a, b, c, d, Y_DITH                   , HF_ACT4        , \
            1,    0,      8,      0,     63) \
  MAP(a, b, c, d, Y_HF_ACT_SP4             , HF_ACT4        , \
            1,    0,      0,    -31,     31) \
  MAP(a, b, c, d, Y_HF_ACT_SP3             , HF_ACT4        , \
            1,    0,     -8,    -31,     31) \
  MAP(a, b, c, d, Y_HF_ACT_SP2             , HF_ACT3        , \
            1,    0,      0,    -31,     31) \
  MAP(a, b, c, d, Y_HF_ACT_SP1             , HF_ACT3        , \
            1,    0,      8,    -31,     31) \
  MAP(a, b, c, d, Y_HF_ACT_SP0             , HF_ACT3        , \
            1,    0,      0,    -31,     31) \
  MAP(a, b, c, d, Y_HF_ACT_Y4              , HF_ACT3        , \
            1,    0,     12,      0,     64) \
  MAP(a, b, c, d, Y_HF_ACT_Y3              , HF_ACT2        , \
            1,    0,     32,      0,     64) \
  MAP(a, b, c, d, Y_HF_ACT_Y2              , HF_ACT2        , \
            1,    0,     32,      0,     64) \
  MAP(a, b, c, d, Y_HF_ACT_Y1              , HF_ACT2        , \
            1,    0,     12,      0,     64) \
  MAP(a, b, c, d, Y_HF_ACT_Y0              , HF_ACT2        , \
            1,    0,     12,      0,     64) \
  MAP(a, b, c, d, Y_HF_ACT_X4              , HF_ACT1        , \
            1,    0,     30,      0,    255) \
  MAP(a, b, c, d, Y_HF_ACT_X3              , HF_ACT1        , \
            1,    0,     25,      0,    255) \
  MAP(a, b, c, d, Y_HF_ACT_X2              , HF_ACT1        , \
            1,    0,     20,      0,    255) \
  MAP(a, b, c, d, Y_HF_ACT_X1              , HF_ACT1        , \
            1,    0,     15,      0,    255) \
  MAP(a, b, c, d, Y_HF_LUMA_SP4            , HF_LUMA4       , \
            1,    0,      0,    -31,     31) \
  MAP(a, b, c, d, Y_HF_LUMA_SP3            , HF_LUMA4       , \
            1,    0,      2,    -31,     31) \
  MAP(a, b, c, d, Y_HF_LUMA_SP2            , HF_LUMA3       , \
            1,    0,      0,    -31,     31) \
  MAP(a, b, c, d, Y_HF_LUMA_SP1            , HF_LUMA3       , \
            1,    0,     -1,    -31,     31) \
  MAP(a, b, c, d, Y_HF_LUMA_SP0            , HF_LUMA3       , \
            1,    0,      0,    -31,     31) \
  MAP(a, b, c, d, Y_HF_LUMA_Y4             , HF_LUMA3       , \
            1,    0,      8,      0,     64) \
  MAP(a, b, c, d, Y_HF_LUMA_Y3             , HF_LUMA2       , \
            1,    0,      0,      0,     64) \
  MAP(a, b, c, d, Y_HF_LUMA_Y2             , HF_LUMA2       , \
            1,    0,      0,      0,     64) \
  MAP(a, b, c, d, Y_HF_LUMA_Y1             , HF_LUMA2       , \
            1,    0,      4,      0,     64) \
  MAP(a, b, c, d, Y_HF_LUMA_Y0             , HF_LUMA2       , \
            1,    0,      4,      0,     64) \
  MAP(a, b, c, d, Y_HF_LUMA_X4             , HF_LUMA1       , \
            1,    0,    240,      0,    255) \
  MAP(a, b, c, d, Y_HF_LUMA_X3             , HF_LUMA1       , \
            1,    0,    208,      0,    255) \
  MAP(a, b, c, d, Y_HF_LUMA_X2             , HF_LUMA1       , \
            1,    0,     48,      0,    255) \
  MAP(a, b, c, d, Y_HF_LUMA_X1             , HF_LUMA1       , \
            1,    0,     16,      0,    255) \
  MAP(a, b, c, d, C_DITH_V                 , ACTC           , \
            1,    0,      8,      0,     63) \
  MAP(a, b, c, d, C_DITH_U                 , ACTC           , \
            1,    0,      8,      0,     63) \
  MAP(a, b, c, d, C_BLD                    , ACTC           , \
            1,    0,     12,      0,     64) \
  MAP(a, b, c, d, TNR_PRE_C_BLD            , TNR_PRE        , \
            2,    0,     64,      0,    255) \
  MAP(a, b, c, d, TNR_PRE_Y_BLD            , TNR_PRE        , \
            2,    0,     64,      0,    255) \
  MAP(a, b, c, d, TNR_MODE                 , TNR_CON1       , \
            2,    0,      0,      0,      3) \
  MAP(a, b, c, d, TNR_GAIN_MIN_RATIO       , TNR_GAIN1      , \
            2,    0,     39,      0,    255) \
  MAP(a, b, c, d, TNR_GAIN0                , TNR_GAIN1      , \
            2,    0,     16,      0,    255) \
  MAP(a, b, c, d, TNR_GAIN1                , TNR_GAIN1      , \
            2,    0,     23,      0,    255) \
  MAP(a, b, c, d, TNR_GAIN2                , TNR_GAIN1      , \
            2,    0,     32,      0,    255) \
  MAP(a, b, c, d, TNR_GAIN3                , TNR_GAIN2      , \
            2,    0,     45,      0,    255) \
  MAP(a, b, c, d, TNR_GAIN4                , TNR_GAIN2      , \
            2,    0,     64,      0,    255) \
  MAP(a, b, c, d, TNR_GAIN5                , TNR_GAIN2      , \
            2,    0,     91,      0,    255) \
  MAP(a, b, c, d, TNR_GAIN6                , TNR_GAIN2      , \
            2,    0,    128,      0,    255) \
  MAP(a, b, c, d, TNR_GAIN7                , TNR_GAIN3      , \
            2,    0,    181,      0,    255) \
  MAP(a, b, c, d, TNR_GAIN8                , TNR_GAIN3      , \
            2,    0,    255,      0,    255) \
  MAP(a, b, c, d, TNR_BLD_MIN_RATIO        , TNR_GAIN3      , \
            2,    0,     29,      0,    255) \
  MAP(a, b, c, d, TNR_BLD0                 , TNR_GAIN3      , \
            2,    0,     16,      0,    255) \
  MAP(a, b, c, d, TNR_BLD1                 , TNR_GAIN4      , \
            2,    0,     20,      0,    255) \
  MAP(a, b, c, d, TNR_BLD2                 , TNR_GAIN4      , \
            2,    0,     25,      0,    255) \
  MAP(a, b, c, d, TNR_BLD3                 , TNR_GAIN4      , \
            2,    0,     32,      0,    255) \
  MAP(a, b, c, d, TNR_BLD4                 , TNR_GAIN4      , \
            2,    0,     40,      0,    255) \
  MAP(a, b, c, d, TNR_BLD5                 , TNR_GAIN5      , \
            2,    0,     51,      0,    255) \
  MAP(a, b, c, d, TNR_BLD6                 , TNR_GAIN5      , \
            2,    0,     64,      0,    255) \
  MAP(a, b, c, d, TNR_BLD7                 , TNR_GAIN5      , \
            2,    0,     81,      0,    255) \
  MAP(a, b, c, d, TNR_BLD8                 , TNR_GAIN5      , \
            2,    0,    102,      0,    255) \
  MAP(a, b, c, d, TNR_C_GAIN               , TNR_GAIN6      , \
            2,    0,     16,      0,     31) \
  MAP(a, b, c, d, TNR_CEN_GAIN             , TNR_GAIN6      , \
            2,    0,      9,      0,     16) \
  MAP(a, b, c, d, TNR_PRE_BLD_MIN_RATIO    , TNR_GAIN6      , \
            2,    0,     29,      0,    255) \
  MAP(a, b, c, d, TNR_PRE_BLD0             , TNR_GAIN6      , \
            2,    0,     16,      0,    255) \
  MAP(a, b, c, d, TNR_PRE_BLD1             , TNR_GAIN7      , \
            2,    0,     20,      0,    255) \
  MAP(a, b, c, d, TNR_PRE_BLD2             , TNR_GAIN7      , \
            2,    0,     25,      0,    255) \
  MAP(a, b, c, d, TNR_PRE_BLD3             , TNR_GAIN7      , \
            2,    0,     32,      0,    255) \
  MAP(a, b, c, d, TNR_PRE_BLD4             , TNR_GAIN7      , \
            2,    0,     40,      0,    255) \
  MAP(a, b, c, d, TNR_PRE_BLD5             , TNR_GAIN8      , \
            2,    0,     51,      0,    255) \
  MAP(a, b, c, d, TNR_PRE_BLD6             , TNR_GAIN8      , \
            2,    0,     64,      0,    255) \
  MAP(a, b, c, d, TNR_PRE_BLD7             , TNR_GAIN8      , \
            2,    0,     81,      0,    255) \
  MAP(a, b, c, d, TNR_PRE_BLD8             , TNR_GAIN8      , \
            2,    0,    102,      0,    255) \
  MAP(a, b, c, d, TNR_PRE_BLD_C_GAIN       , TNR_GAIN9      , \
            2,    0,     16,      0,     31) \

#endif  // AAA_ISPHAL_SRC_V3_ISP_MGR_HELPER_MSYUV_MGR_FW_MSYUV_REGTBL_REGTBL_SNR_H_
