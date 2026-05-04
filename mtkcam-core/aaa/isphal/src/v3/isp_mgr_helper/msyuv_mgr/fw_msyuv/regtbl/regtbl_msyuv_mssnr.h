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

#ifndef AAA_ISPHAL_SRC_V3_ISP_MGR_HELPER_MSYUV_MGR_FW_MSYUV_REGTBL_REGTBL_MSYUV_MSSNR_H_
#define AAA_ISPHAL_SRC_V3_ISP_MGR_HELPER_MSYUV_MGR_FW_MSYUV_REGTBL_REGTBL_MSYUV_MSSNR_H_

/*MAP(a, b, c, d, RegName                  , GroupName      ,
      SwClass, Type, DefVal, MinVal, MaxVal)*/
#define REGTBL_MSYUV_MSSNR_F0(MAP, a, b, c, d) \
  MAP(a, b, c, d, TNR_IN_Y_STD             , TNR_STD        , \
            1,    0,      0,      0,   2047) \
  MAP(a, b, c, d, TNR_GAIN_WEI             , TNR_CONG       , \
            1,    0,    255,      0,    255) \
  MAP(a, b, c, d, TNR_BLD_WEI              , TNR_CONG       , \
            1,    0,    255,      0,    255) \
  MAP(a, b, c, d, TNR_GAIN_OCCL            , TNR_GAIN       , \
            1,    0,     64,      0,   1024) \
  MAP(a, b, c, d, TNR_GAIN_MO              , TNR_GAIN       , \
            1,    0,     64,      0,    255) \
  MAP(a, b, c, d, TNR_GAIN                 , TNR            , \
            1,    0,     64,      0,   1024) \
  MAP(a, b, c, d, TNR_BLD                  , TNR            , \
            1,    0,     64,      0,   1024) \
  MAP(a, b, c, d, TNR_CEN_GAIN             , TNR            , \
            1,    0,     16,      0,     16) \
  MAP(a, b, c, d, TNR_C_GAIN               , TNR            , \
            1,    0,     16,      0,     31) \
  MAP(a, b, c, d, TNR_PRE_BLD              , TNR_PRE        , \
            1,    0,     64,      0,   1024) \
  MAP(a, b, c, d, TNR_PRE_BLD_C_GAIN       , TNR_PRE        , \
            1,    0,     16,      0,     31) \
  MAP(a, b, c, d, TNR_PRE_Y_BLD            , TNR_PRE        , \
            1,    0,     64,      0,    255) \
  MAP(a, b, c, d, TNR_PRE_C_BLD            , TNR_PRE        , \
            1,    0,     64,      0,    255) \
  MAP(a, b, c, d, RSV1                     , RSV1           , \
            1,    0,      0,      0, 2147483647) \
  MAP(a, b, c, d, RSV2                     , RSV2           , \
            1,    0,      0,      0, 2147483647) \

/*MAP(a, b, c, d, RegName                  , GroupName      ,
      SwClass, Type, DefVal, MinVal, MaxVal)*/
#define REGTBL_MSYUV_MSSNR_F1(MAP, a, b, c, d) \
  MAP(a, b, c, d, ENY                      , CTRL           , \
            1,    0,      1,      0,      1) \
  MAP(a, b, c, d, ENC                      , CTRL           , \
            1,    0,      1,      0,      1) \
  MAP(a, b, c, d, Y_L3_OFF                 , CTRL           , \
            1,    0,      1,      0,      1) \
  MAP(a, b, c, d, Y_PFLT_IDX               , FLT            , \
            1,    0,      2,      0,      2) \
  MAP(a, b, c, d, Y_FLT1_IDX               , FLT            , \
            1,    0,      0,      0,      1) \
  MAP(a, b, c, d, Y_FLT2_IDX               , FLT            , \
            1,    0,      0,      0,      2) \
  MAP(a, b, c, d, Y_FLT3_IDX               , FLT            , \
            1,    0,      0,      0,      4) \
  MAP(a, b, c, d, C_FLT_IDX                , FLT            , \
            1,    0,      0,      0,      1) \
  MAP(a, b, c, d, Y_SM_EDGE                , SM_EDGE        , \
            1,    0,      0,      0,      7) \
  MAP(a, b, c, d, Y_SM_EDGE_TH             , SM_EDGE        , \
            1,    0,     32,      0,    255) \
  MAP(a, b, c, d, Y_SM_EDGE_SL             , SM_EDGE        , \
            1,    0,      3,      0,      8) \
  MAP(a, b, c, d, Y_SM_EDGE_STR            , SM_EDGE        , \
            1,    0,     16,      0,    255) \
  MAP(a, b, c, d, C_SM_EDGE                , SM_EDGE        , \
            1,    0,      0,      0,      3) \
  MAP(a, b, c, d, C_SM_EDGE_STR            , SM_EDGE        , \
            1,    0,      0,      0,      4) \
  MAP(a, b, c, d, Y_NLM_EDGE_TH            , NLM            , \
            1,    0,    255,      0,    255) \
  MAP(a, b, c, d, Y_NLM_EDGE_SL            , NLM            , \
            1,    0,      8,      0,     63) \
  MAP(a, b, c, d, Y_NLM_ACT_TH             , NLM            , \
            1,    0,      0,      0,    255) \
  MAP(a, b, c, d, Y_NLM_ACT_SL             , NLM            , \
            1,    0,      8,      0,     63) \
  MAP(a, b, c, d, Y_IM_TH                  , IM             , \
            1,    0,    255,      0,    255) \
  MAP(a, b, c, d, Y_IM_ACT_TH              , IM             , \
            1,    0,     16,      0,    255) \
  MAP(a, b, c, d, Y_IM_DECT_LV             , IM             , \
            1,    0,      4,      0,      7) \
  MAP(a, b, c, d, CEN_GAIN                 , CEN            , \
            1,    0,      0,      0,     16) \
  MAP(a, b, c, d, Y_SLOPE_TH               , LR             , \
            1,    0,      0,      0,    255) \
  MAP(a, b, c, d, C_ALPHA_TH               , LR             , \
            1,    0,      0,      0,     63) \
  MAP(a, b, c, d, Y_CPX1                   , Y_GAIN1        , \
            1,    0,     16,      0,    255) \
  MAP(a, b, c, d, Y_CPX2                   , Y_GAIN1        , \
            1,    0,     32,      0,    255) \
  MAP(a, b, c, d, Y_CPX3                   , Y_GAIN1        , \
            1,    0,     64,      0,    255) \
  MAP(a, b, c, d, Y_CPX4                   , Y_GAIN1        , \
            1,    0,     96,      0,    255) \
  MAP(a, b, c, d, Y_CPX5                   , Y_GAIN2        , \
            1,    0,    128,      0,    255) \
  MAP(a, b, c, d, Y_CPX6                   , Y_GAIN2        , \
            1,    0,    160,      0,    255) \
  MAP(a, b, c, d, Y_CPX7                   , Y_GAIN2        , \
            1,    0,    192,      0,    255) \
  MAP(a, b, c, d, Y_CPX8                   , Y_GAIN2        , \
            1,    0,    224,      0,    255) \
  MAP(a, b, c, d, Y_SCALE_CPY0             , Y_GAIN3        , \
            1,    0,     16,      0,     16) \
  MAP(a, b, c, d, Y_SCALE_CPY1             , Y_GAIN3        , \
            1,    0,     16,      0,     16) \
  MAP(a, b, c, d, Y_SCALE_CPY2             , Y_GAIN3        , \
            1,    0,     16,      0,     16) \
  MAP(a, b, c, d, Y_SCALE_CPY3             , Y_GAIN3        , \
            1,    0,     16,      0,     16) \
  MAP(a, b, c, d, Y_SCALE_CPY4             , Y_GAIN3        , \
            1,    0,     16,      0,     16) \
  MAP(a, b, c, d, Y_SCALE_CPY5             , Y_GAIN3        , \
            1,    0,     16,      0,     16) \
  MAP(a, b, c, d, Y_SCALE_CPY6             , Y_GAIN4        , \
            1,    0,     16,      0,     16) \
  MAP(a, b, c, d, Y_SCALE_CPY7             , Y_GAIN4        , \
            1,    0,     16,      0,     16) \
  MAP(a, b, c, d, Y_SCALE_CPY8             , Y_GAIN4        , \
            1,    0,     16,      0,     16) \
  MAP(a, b, c, d, Y_SCALE_SP8              , Y_GAIN4        , \
            1,    0,      0,    -15,     15) \
  MAP(a, b, c, d, SLK_STR                  , SLK            , \
            1,    0,     16,      0,     64) \
  MAP(a, b, c, d, Y_STD                    , STD1           , \
            1,    0,      0,      0,   2047) \
  MAP(a, b, c, d, C_STD                    , STD1           , \
            1,    0,      0,      0,   2047) \
  MAP(a, b, c, d, C_REF_Y_STD              , STD2           , \
            1,    0,   1980,      0,   2047) \
  MAP(a, b, c, d, C_REF_Y_EDGE_STD         , STD2           , \
            1,    0,   1980,      0,   2047) \
  MAP(a, b, c, d, STD_ADAPTIVE             , STD2           , \
            1,    0,     63,      0,     63) \
  MAP(a, b, c, d, Y_L1_RNG_RAT_TH          , ML             , \
            1,    0,     12,      0,     15) \
  MAP(a, b, c, d, Y_L2_RNG_RAT_TH          , ML             , \
            1,    0,     12,      0,     15) \
  MAP(a, b, c, d, Y_L3_RNG_RAT_TH          , ML             , \
            1,    0,     12,      0,     15) \
  MAP(a, b, c, d, Y_L0_HF_W                , HF_W           , \
            1,    0,     16,      0,     63) \
  MAP(a, b, c, d, Y_L1_HF_W                , HF_W           , \
            1,    0,     16,      0,     63) \
  MAP(a, b, c, d, Y_L2_HF_W                , HF_W           , \
            1,    0,     16,      0,     63) \
  MAP(a, b, c, d, Y_L3_HF_W                , HF_W           , \
            1,    0,     16,      0,     63) \
  MAP(a, b, c, d, Y_BLD                    , BLD            , \
            1,    0,      0,      0,     64) \
  MAP(a, b, c, d, C_BLD                    , BLD            , \
            1,    0,      0,      0,     64) \
  MAP(a, b, c, d, Y_DITH                   , DITH           , \
            1,    0,      0,      0,     63) \
  MAP(a, b, c, d, C_DITH                   , DITH           , \
            1,    0,      0,      0,     63) \
  MAP(a, b, c, d, Y_ACT_BLD                , ACT_BLD        , \
            1,    0,      0,      0,     32) \
  MAP(a, b, c, d, TNR_GAIN_WEI             , TNR_CONG       , \
            1,    0,    255,      0,    255) \
  MAP(a, b, c, d, TNR_BLD_WEI              , TNR_CONG       , \
            1,    0,    255,      0,    255) \
  MAP(a, b, c, d, TNR_GAIN_OCCL            , TNR_GAIN       , \
            1,    0,     64,      0,   1024) \
  MAP(a, b, c, d, TNR_GAIN_MO              , TNR_GAIN       , \
            1,    0,     64,      0,    255) \
  MAP(a, b, c, d, TNR_GAIN                 , TNR            , \
            1,    0,     64,      0,   1024) \
  MAP(a, b, c, d, TNR_BLD                  , TNR            , \
            1,    0,     64,      0,   1024) \
  MAP(a, b, c, d, TNR_CEN_GAIN             , TNR            , \
            1,    0,     16,      0,     16) \
  MAP(a, b, c, d, TNR_C_GAIN               , TNR            , \
            1,    0,     16,      0,     31) \
  MAP(a, b, c, d, TNR_PRE_BLD              , TNR_PRE        , \
            1,    0,     64,      0,   1024) \
  MAP(a, b, c, d, TNR_PRE_BLD_C_GAIN       , TNR_PRE        , \
            1,    0,     16,      0,     31) \
  MAP(a, b, c, d, TNR_PRE_Y_BLD            , TNR_PRE        , \
            1,    0,     64,      0,    255) \
  MAP(a, b, c, d, TNR_PRE_C_BLD            , TNR_PRE        , \
            1,    0,     64,      0,    255) \
  MAP(a, b, c, d, RSV1                     , RSV1           , \
            1,    0,      0,      0, 2147483647) \
  MAP(a, b, c, d, RSV2                     , RSV2           , \
            1,    0,      0,      0, 2147483647) \

/*MAP(a, b, c, d, RegName                  , GroupName      ,
      SwClass, Type, DefVal, MinVal, MaxVal)*/
#define REGTBL_MSYUV_MSSNR_F2(MAP, a, b, c, d) \
  MAP(a, b, c, d, ENY                      , CTRL           , \
            1,    0,      1,      0,      1) \
  MAP(a, b, c, d, ENC                      , CTRL           , \
            1,    0,      1,      0,      1) \
  MAP(a, b, c, d, Y_L3_OFF                 , CTRL           , \
            1,    0,      1,      0,      1) \
  MAP(a, b, c, d, CEN_GAIN                 , CEN            , \
            1,    0,      0,      0,     16) \
  MAP(a, b, c, d, Y_SLOPE_TH               , LR             , \
            1,    0,      0,      0,    255) \
  MAP(a, b, c, d, C_ALPHA_TH               , LR             , \
            1,    0,      0,      0,     63) \
  MAP(a, b, c, d, SLK_STR                  , SLK            , \
            1,    0,     16,      0,     64) \
  MAP(a, b, c, d, Y_STD                    , STD1           , \
            1,    0,      0,      0,   2047) \
  MAP(a, b, c, d, C_STD                    , STD1           , \
            1,    0,      0,      0,   2047) \
  MAP(a, b, c, d, C_REF_Y_STD              , STD2           , \
            1,    0,   1980,      0,   2047) \
  MAP(a, b, c, d, STD_ADAPTIVE             , STD2           , \
            1,    0,     63,      0,     63) \
  MAP(a, b, c, d, Y_L1_RNG_RAT_TH          , ML             , \
            1,    0,     12,      0,     15) \
  MAP(a, b, c, d, Y_L2_RNG_RAT_TH          , ML             , \
            1,    0,     12,      0,     15) \
  MAP(a, b, c, d, Y_L3_RNG_RAT_TH          , ML             , \
            1,    0,     12,      0,     15) \
  MAP(a, b, c, d, Y_L0_HF_W                , HF_W           , \
            1,    0,     16,      0,     63) \
  MAP(a, b, c, d, Y_L1_HF_W                , HF_W           , \
            1,    0,     16,      0,     63) \
  MAP(a, b, c, d, Y_L2_HF_W                , HF_W           , \
            1,    0,     16,      0,     63) \
  MAP(a, b, c, d, Y_L3_HF_W                , HF_W           , \
            1,    0,     16,      0,     63) \
  MAP(a, b, c, d, Y_BLD                    , BLD            , \
            1,    0,      0,      0,     64) \
  MAP(a, b, c, d, C_BLD                    , BLD            , \
            1,    0,      0,      0,     64) \
  MAP(a, b, c, d, Y_DITH                   , DITH           , \
            1,    0,      0,      0,     63) \
  MAP(a, b, c, d, C_DITH                   , DITH           , \
            1,    0,      0,      0,     63) \
  MAP(a, b, c, d, Y_ACT_BLD                , ACT_BLD        , \
            1,    0,      0,      0,     32) \
  MAP(a, b, c, d, TNR_GAIN_WEI             , TNR_CONG       , \
            1,    0,    255,      0,    255) \
  MAP(a, b, c, d, TNR_BLD_WEI              , TNR_CONG       , \
            1,    0,    255,      0,    255) \
  MAP(a, b, c, d, TNR_GAIN_OCCL            , TNR_GAIN       , \
            1,    0,     64,      0,   1024) \
  MAP(a, b, c, d, TNR_GAIN_MO              , TNR_GAIN       , \
            1,    0,     64,      0,    255) \
  MAP(a, b, c, d, TNR_GAIN                 , TNR            , \
            1,    0,     64,      0,   1024) \
  MAP(a, b, c, d, TNR_BLD                  , TNR            , \
            1,    0,     64,      0,   1024) \
  MAP(a, b, c, d, TNR_CEN_GAIN             , TNR            , \
            1,    0,     16,      0,     16) \
  MAP(a, b, c, d, TNR_C_GAIN               , TNR            , \
            1,    0,     16,      0,     31) \
  MAP(a, b, c, d, TNR_PRE_BLD              , TNR_PRE        , \
            1,    0,     64,      0,   1024) \
  MAP(a, b, c, d, TNR_PRE_BLD_C_GAIN       , TNR_PRE        , \
            1,    0,     16,      0,     31) \
  MAP(a, b, c, d, TNR_PRE_Y_BLD            , TNR_PRE        , \
            1,    0,     64,      0,    255) \
  MAP(a, b, c, d, TNR_PRE_C_BLD            , TNR_PRE        , \
            1,    0,     64,      0,    255) \
  MAP(a, b, c, d, RSV1                     , RSV1           , \
            1,    0,      0,      0, 2147483647) \
  MAP(a, b, c, d, RSV2                     , RSV2           , \
            1,    0,      0,      0, 2147483647) \

/*MAP(a, b, c, d, RegName                  , GroupName      ,
      SwClass, Type, DefVal, MinVal, MaxVal)*/
#define REGTBL_MSYUV_MSSNR_F3(MAP, a, b, c, d) \
  MAP(a, b, c, d, ENY                      , CTRL           , \
            1,    0,      1,      0,      1) \
  MAP(a, b, c, d, ENC                      , CTRL           , \
            1,    0,      1,      0,      1) \
  MAP(a, b, c, d, Y_L3_OFF                 , CTRL           , \
            1,    0,      1,      0,      1) \
  MAP(a, b, c, d, CEN_GAIN                 , CEN            , \
            1,    0,      0,      0,     16) \
  MAP(a, b, c, d, Y_SLOPE_TH               , LR             , \
            1,    0,      0,      0,    255) \
  MAP(a, b, c, d, C_ALPHA_TH               , LR             , \
            1,    0,      0,      0,     63) \
  MAP(a, b, c, d, SLK_STR                  , SLK            , \
            1,    0,     16,      0,     64) \
  MAP(a, b, c, d, Y_STD                    , STD1           , \
            1,    0,      0,      0,   2047) \
  MAP(a, b, c, d, C_STD                    , STD1           , \
            1,    0,      0,      0,   2047) \
  MAP(a, b, c, d, C_REF_Y_STD              , STD2           , \
            1,    0,   1980,      0,   2047) \
  MAP(a, b, c, d, STD_ADAPTIVE             , STD2           , \
            1,    0,     63,      0,     63) \
  MAP(a, b, c, d, Y_L1_RNG_RAT_TH          , ML             , \
            1,    0,     12,      0,     15) \
  MAP(a, b, c, d, Y_L2_RNG_RAT_TH          , ML             , \
            1,    0,     12,      0,     15) \
  MAP(a, b, c, d, Y_L3_RNG_RAT_TH          , ML             , \
            1,    0,     12,      0,     15) \
  MAP(a, b, c, d, Y_L0_HF_W                , HF_W           , \
            1,    0,     16,      0,     63) \
  MAP(a, b, c, d, Y_L1_HF_W                , HF_W           , \
            1,    0,     16,      0,     63) \
  MAP(a, b, c, d, Y_L2_HF_W                , HF_W           , \
            1,    0,     16,      0,     63) \
  MAP(a, b, c, d, Y_L3_HF_W                , HF_W           , \
            1,    0,     16,      0,     63) \
  MAP(a, b, c, d, Y_BLD                    , BLD            , \
            1,    0,      0,      0,     64) \
  MAP(a, b, c, d, C_BLD                    , BLD            , \
            1,    0,      0,      0,     64) \
  MAP(a, b, c, d, Y_DITH                   , DITH           , \
            1,    0,      0,      0,     63) \
  MAP(a, b, c, d, C_DITH                   , DITH           , \
            1,    0,      0,      0,     63) \
  MAP(a, b, c, d, Y_ACT_BLD                , ACT_BLD        , \
            1,    0,      0,      0,     32) \
  MAP(a, b, c, d, TNR_GAIN_WEI             , TNR_CONG       , \
            1,    0,    255,      0,    255) \
  MAP(a, b, c, d, TNR_BLD_WEI              , TNR_CONG       , \
            1,    0,    255,      0,    255) \
  MAP(a, b, c, d, TNR_GAIN_OCCL            , TNR_GAIN       , \
            1,    0,     64,      0,   1024) \
  MAP(a, b, c, d, TNR_GAIN_MO              , TNR_GAIN       , \
            1,    0,     64,      0,    255) \
  MAP(a, b, c, d, TNR_GAIN                 , TNR            , \
            1,    0,     64,      0,   1024) \
  MAP(a, b, c, d, TNR_BLD                  , TNR            , \
            1,    0,     64,      0,   1024) \
  MAP(a, b, c, d, TNR_CEN_GAIN             , TNR            , \
            1,    0,     16,      0,     16) \
  MAP(a, b, c, d, TNR_C_GAIN               , TNR            , \
            1,    0,     16,      0,     31) \
  MAP(a, b, c, d, TNR_PRE_BLD              , TNR_PRE        , \
            1,    0,     64,      0,   1024) \
  MAP(a, b, c, d, TNR_PRE_BLD_C_GAIN       , TNR_PRE        , \
            1,    0,     16,      0,     31) \
  MAP(a, b, c, d, TNR_PRE_Y_BLD            , TNR_PRE        , \
            1,    0,     64,      0,    255) \
  MAP(a, b, c, d, TNR_PRE_C_BLD            , TNR_PRE        , \
            1,    0,     64,      0,    255) \
  MAP(a, b, c, d, RSV1                     , RSV1           , \
            1,    0,      0,      0, 2147483647) \
  MAP(a, b, c, d, RSV2                     , RSV2           , \
            1,    0,      0,      0, 2147483647) \

/*MAP(a, b, c, d, RegName                  , GroupName      ,
      SwClass, Type, DefVal, MinVal, MaxVal)*/
#define REGTBL_MSYUV_MSSNR_F4(MAP, a, b, c, d) \
  MAP(a, b, c, d, ENY                      , CTRL           , \
            1,    0,      1,      0,      1) \
  MAP(a, b, c, d, ENC                      , CTRL           , \
            1,    0,      1,      0,      1) \
  MAP(a, b, c, d, Y_L3_OFF                 , CTRL           , \
            1,    0,      1,      0,      1) \
  MAP(a, b, c, d, CEN_GAIN                 , CEN            , \
            1,    0,      0,      0,     16) \
  MAP(a, b, c, d, Y_SLOPE_TH               , LR             , \
            1,    0,      0,      0,    255) \
  MAP(a, b, c, d, C_ALPHA_TH               , LR             , \
            1,    0,      0,      0,     63) \
  MAP(a, b, c, d, SLK_STR                  , SLK            , \
            1,    0,     16,      0,     64) \
  MAP(a, b, c, d, Y_STD                    , STD1           , \
            1,    0,      0,      0,   2047) \
  MAP(a, b, c, d, C_STD                    , STD1           , \
            1,    0,      0,      0,   2047) \
  MAP(a, b, c, d, C_REF_Y_STD              , STD2           , \
            1,    0,   1980,      0,   2047) \
  MAP(a, b, c, d, STD_ADAPTIVE             , STD2           , \
            1,    0,     63,      0,     63) \
  MAP(a, b, c, d, Y_L1_RNG_RAT_TH          , ML             , \
            1,    0,     12,      0,     15) \
  MAP(a, b, c, d, Y_L2_RNG_RAT_TH          , ML             , \
            1,    0,     12,      0,     15) \
  MAP(a, b, c, d, Y_L3_RNG_RAT_TH          , ML             , \
            1,    0,     12,      0,     15) \
  MAP(a, b, c, d, Y_L0_HF_W                , HF_W           , \
            1,    0,     16,      0,     63) \
  MAP(a, b, c, d, Y_L1_HF_W                , HF_W           , \
            1,    0,     16,      0,     63) \
  MAP(a, b, c, d, Y_L2_HF_W                , HF_W           , \
            1,    0,     16,      0,     63) \
  MAP(a, b, c, d, Y_L3_HF_W                , HF_W           , \
            1,    0,     16,      0,     63) \
  MAP(a, b, c, d, Y_BLD                    , BLD            , \
            1,    0,      0,      0,     64) \
  MAP(a, b, c, d, C_BLD                    , BLD            , \
            1,    0,      0,      0,     64) \
  MAP(a, b, c, d, Y_DITH                   , DITH           , \
            1,    0,      0,      0,     63) \
  MAP(a, b, c, d, C_DITH                   , DITH           , \
            1,    0,      0,      0,     63) \
  MAP(a, b, c, d, Y_ACT_BLD                , ACT_BLD        , \
            1,    0,      0,      0,     32) \
  MAP(a, b, c, d, TNR_GAIN_WEI             , TNR_CONG       , \
            1,    0,    255,      0,    255) \
  MAP(a, b, c, d, TNR_BLD_WEI              , TNR_CONG       , \
            1,    0,    255,      0,    255) \
  MAP(a, b, c, d, TNR_GAIN_OCCL            , TNR_GAIN       , \
            1,    0,     64,      0,   1024) \
  MAP(a, b, c, d, TNR_GAIN_MO              , TNR_GAIN       , \
            1,    0,     64,      0,    255) \
  MAP(a, b, c, d, TNR_GAIN                 , TNR            , \
            1,    0,     64,      0,   1024) \
  MAP(a, b, c, d, TNR_BLD                  , TNR            , \
            1,    0,     64,      0,   1024) \
  MAP(a, b, c, d, TNR_CEN_GAIN             , TNR            , \
            1,    0,     16,      0,     16) \
  MAP(a, b, c, d, TNR_C_GAIN               , TNR            , \
            1,    0,     16,      0,     31) \
  MAP(a, b, c, d, TNR_PRE_BLD              , TNR_PRE        , \
            1,    0,     64,      0,   1024) \
  MAP(a, b, c, d, TNR_PRE_BLD_C_GAIN       , TNR_PRE        , \
            1,    0,     16,      0,     31) \
  MAP(a, b, c, d, TNR_PRE_Y_BLD            , TNR_PRE        , \
            1,    0,     64,      0,    255) \
  MAP(a, b, c, d, TNR_PRE_C_BLD            , TNR_PRE        , \
            1,    0,     64,      0,    255) \
  MAP(a, b, c, d, RSV1                     , RSV1           , \
            1,    0,      0,      0, 2147483647) \
  MAP(a, b, c, d, RSV2                     , RSV2           , \
            1,    0,      0,      0, 2147483647) \

/*MAP(a, b, c, d, RegName                  , GroupName      ,
      SwClass, Type, DefVal, MinVal, MaxVal)*/
#define REGTBL_MSYUV_MSSNR_F5(MAP, a, b, c, d) \
  MAP(a, b, c, d, ENY                      , CTRL           , \
            1,    0,      1,      0,      1) \
  MAP(a, b, c, d, ENC                      , CTRL           , \
            1,    0,      1,      0,      1) \
  MAP(a, b, c, d, Y_L3_OFF                 , CTRL           , \
            1,    0,      1,      0,      1) \
  MAP(a, b, c, d, CEN_GAIN                 , CEN            , \
            1,    0,      0,      0,     16) \
  MAP(a, b, c, d, Y_SLOPE_TH               , LR             , \
            1,    0,      0,      0,    255) \
  MAP(a, b, c, d, C_ALPHA_TH               , LR             , \
            1,    0,      0,      0,     63) \
  MAP(a, b, c, d, SLK_STR                  , SLK            , \
            1,    0,     16,      0,     64) \
  MAP(a, b, c, d, Y_STD                    , STD1           , \
            1,    0,      0,      0,   2047) \
  MAP(a, b, c, d, C_STD                    , STD1           , \
            1,    0,      0,      0,   2047) \
  MAP(a, b, c, d, C_REF_Y_STD              , STD2           , \
            1,    0,   1980,      0,   2047) \
  MAP(a, b, c, d, STD_ADAPTIVE             , STD2           , \
            1,    0,     63,      0,     63) \
  MAP(a, b, c, d, Y_L1_RNG_RAT_TH          , ML             , \
            1,    0,     12,      0,     15) \
  MAP(a, b, c, d, Y_L2_RNG_RAT_TH          , ML             , \
            1,    0,     12,      0,     15) \
  MAP(a, b, c, d, Y_L3_RNG_RAT_TH          , ML             , \
            1,    0,     12,      0,     15) \
  MAP(a, b, c, d, Y_L0_HF_W                , HF_W           , \
            1,    0,     16,      0,     63) \
  MAP(a, b, c, d, Y_L1_HF_W                , HF_W           , \
            1,    0,     16,      0,     63) \
  MAP(a, b, c, d, Y_L2_HF_W                , HF_W           , \
            1,    0,     16,      0,     63) \
  MAP(a, b, c, d, Y_L3_HF_W                , HF_W           , \
            1,    0,     16,      0,     63) \
  MAP(a, b, c, d, Y_BLD                    , BLD            , \
            1,    0,      0,      0,     64) \
  MAP(a, b, c, d, C_BLD                    , BLD            , \
            1,    0,      0,      0,     64) \
  MAP(a, b, c, d, Y_DITH                   , DITH           , \
            1,    0,      0,      0,     63) \
  MAP(a, b, c, d, C_DITH                   , DITH           , \
            1,    0,      0,      0,     63) \
  MAP(a, b, c, d, Y_ACT_BLD                , ACT_BLD        , \
            1,    0,      0,      0,     32) \
  MAP(a, b, c, d, TNR_GAIN_WEI             , TNR_CONG       , \
            1,    0,    255,      0,    255) \
  MAP(a, b, c, d, TNR_BLD_WEI              , TNR_CONG       , \
            1,    0,    255,      0,    255) \
  MAP(a, b, c, d, TNR_GAIN_OCCL            , TNR_GAIN       , \
            1,    0,     64,      0,   1024) \
  MAP(a, b, c, d, TNR_GAIN_MO              , TNR_GAIN       , \
            1,    0,     64,      0,    255) \
  MAP(a, b, c, d, TNR_GAIN                 , TNR            , \
            1,    0,     64,      0,   1024) \
  MAP(a, b, c, d, TNR_BLD                  , TNR            , \
            1,    0,     64,      0,   1024) \
  MAP(a, b, c, d, TNR_CEN_GAIN             , TNR            , \
            1,    0,     16,      0,     16) \
  MAP(a, b, c, d, TNR_C_GAIN               , TNR            , \
            1,    0,     16,      0,     31) \
  MAP(a, b, c, d, TNR_PRE_BLD              , TNR_PRE        , \
            1,    0,     64,      0,   1024) \
  MAP(a, b, c, d, TNR_PRE_BLD_C_GAIN       , TNR_PRE        , \
            1,    0,     16,      0,     31) \
  MAP(a, b, c, d, TNR_PRE_Y_BLD            , TNR_PRE        , \
            1,    0,     64,      0,    255) \
  MAP(a, b, c, d, TNR_PRE_C_BLD            , TNR_PRE        , \
            1,    0,     64,      0,    255) \
  MAP(a, b, c, d, RSV1                     , RSV1           , \
            1,    0,      0,      0, 2147483647) \
  MAP(a, b, c, d, RSV2                     , RSV2           , \
            1,    0,      0,      0, 2147483647) \

#endif  // AAA_ISPHAL_SRC_V3_ISP_MGR_HELPER_MSYUV_MGR_FW_MSYUV_REGTBL_REGTBL_MSYUV_MSSNR_H_
