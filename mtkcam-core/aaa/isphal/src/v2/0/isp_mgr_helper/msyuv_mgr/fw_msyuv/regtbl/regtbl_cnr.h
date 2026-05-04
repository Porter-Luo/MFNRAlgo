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
 * MediaTek Inc. (C) 2021. All rights reserved.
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

#ifndef AAA_ISPHAL_SRC_V2_0_ISP_MGR_HELPER_MSYUV_MGR_FW_MSYUV_REGTBL_REGTBL_CNR_H_
#define AAA_ISPHAL_SRC_V2_0_ISP_MGR_HELPER_MSYUV_MGR_FW_MSYUV_REGTBL_REGTBL_CNR_H_

/*MAP(a, b, c, d, RegName                  , GroupName      ,
      SwClass, Type, DefVal, MinVal, MaxVal)*/
#define REGTBL_CNR(MAP, a, b, c, d) \
  MAP(a, b, c, d, CNR_SLK_LINK             , CTRL           , \
            1,    0,      1,      0,      1) \
  MAP(a, b, c, d, CNR_VER_C_REF_Y          , CTRL           , \
            1,    0,      1,      0,      1) \
  MAP(a, b, c, d, CNR_SCALE_MODE           , CTRL           , \
            2,    0,      0,      0,      1) \
  MAP(a, b, c, d, VIDEO_MODE               , CTRL           , \
            1,    0,      0,      0,      1) \
  MAP(a, b, c, d, LBIT_MODE                , CTRL           , \
            1,    0,      0,      0,      1) \
  MAP(a, b, c, d, SPK_EN                   , CTRL           , \
            1,    0,      1,      0,      1) \
  MAP(a, b, c, d, CNR_ENC                  , CTRL           , \
            1,    0,      1,      0,      1) \
  MAP(a, b, c, d, CNR_Y_CPX3               , YLUT1          , \
            1,    0,    160,      0,    255) \
  MAP(a, b, c, d, CNR_Y_CPX2               , YLUT1          , \
            1,    0,    120,      0,    255) \
  MAP(a, b, c, d, CNR_Y_CPX1               , YLUT1          , \
            1,    0,     40,      0,    255) \
  MAP(a, b, c, d, CNR_Y_SCALE_CPY3         , YLUT2          , \
            1,    0,     16,      0,     16) \
  MAP(a, b, c, d, CNR_Y_SCALE_CPY2         , YLUT2          , \
            1,    0,     16,      0,     16) \
  MAP(a, b, c, d, CNR_Y_SCALE_CPY1         , YLUT2          , \
            1,    0,     16,      0,     16) \
  MAP(a, b, c, d, CNR_Y_SCALE_CPY0         , YLUT2          , \
            1,    0,     16,      0,     16) \
  MAP(a, b, c, d, CNR_Y_SCALE_SP3          , YLUT3          , \
            1,    0,      0,    -15,     15) \
  MAP(a, b, c, d, CNR_Y_SCALE_SP2          , YLUT3          , \
            1,    0,      0,    -15,     15) \
  MAP(a, b, c, d, CNR_Y_SCALE_SP1          , YLUT3          , \
            1,    0,      0,    -15,     15) \
  MAP(a, b, c, d, CNR_Y_SCALE_SP0          , YLUT3          , \
            1,    0,      0,    -15,     15) \
  MAP(a, b, c, d, CNR_SLK_X3               , SLUT1          , \
            1,    0,    192,      0,    255) \
  MAP(a, b, c, d, CNR_SLK_X2               , SLUT1          , \
            1,    0,    128,      0,    255) \
  MAP(a, b, c, d, CNR_SLK_X1               , SLUT1          , \
            1,    0,     64,      0,    255) \
  MAP(a, b, c, d, CNR_SLK_GAIN3            , SLUT2          , \
            1,    0,     28,      8,     63) \
  MAP(a, b, c, d, CNR_SLK_GAIN2            , SLUT2          , \
            1,    0,     24,      8,     63) \
  MAP(a, b, c, d, CNR_SLK_GAIN1            , SLUT2          , \
            1,    0,     20,      8,     63) \
  MAP(a, b, c, d, CNR_SLK_GAIN0            , SLUT2          , \
            1,    0,     16,      8,     63) \
  MAP(a, b, c, d, CNR_SLK_SP3              , SLUT3          , \
            1,    0,      8,    -31,     31) \
  MAP(a, b, c, d, CNR_SLK_SP2              , SLUT3          , \
            1,    0,      8,    -31,     31) \
  MAP(a, b, c, d, CNR_SLK_SP1              , SLUT3          , \
            1,    0,      8,    -31,     31) \
  MAP(a, b, c, d, CNR_SLK_SP0              , SLUT3          , \
            1,    0,      8,    -31,     31) \
  MAP(a, b, c, d, CNR_FLT_RNG2             , RNG1           , \
            1,    0,   1985,      0,   8191) \
  MAP(a, b, c, d, CNR_FLT_RNG1             , RNG1           , \
            1,    0,   1058,      0,   8191) \
  MAP(a, b, c, d, CNR_FLT_RNG_ACC          , RNG2           , \
            1,    0,     11,      0,     15) \
  MAP(a, b, c, d, CNR_FLT_RNG4             , RNG2           , \
            1,    0,   4176,      0,   8191) \
  MAP(a, b, c, d, CNR_FLT_RNG3             , RNG2           , \
            1,    0,   2868,      0,   8191) \
  MAP(a, b, c, d, CNR_CR_STD               , STD1           , \
            1,    0,     12,      0,   2047) \
  MAP(a, b, c, d, CNR_CB_STD               , STD1           , \
            1,    0,     12,      0,   2047) \
  MAP(a, b, c, d, CNR_C_REF_Y_EDGE_STD     , STD2           , \
            1,    0,   1980,      0,   2047) \
  MAP(a, b, c, d, CNR_C_REF_Y_STD          , STD2           , \
            1,    0,     50,      0,   2047) \
  MAP(a, b, c, d, CNR_C_LDT_GAIN_COV_Y2    , LLUT1          , \
            1,    0,     16,      0,    255) \
  MAP(a, b, c, d, CNR_C_LDT_GAIN_COV_Y1    , LLUT1          , \
            1,    0,     16,      0,    255) \
  MAP(a, b, c, d, CNR_C_LDT_GAIN_COV_X2    , LLUT1          , \
            1,    0,      0,      0,    255) \
  MAP(a, b, c, d, CNR_C_LDT_GAIN_COV_X1    , LLUT1          , \
            1,    0,      0,      0,    255) \
  MAP(a, b, c, d, CNR_C_LDT_GAIN_VAR_Y2    , LLUT2          , \
            1,    0,     16,      0,    255) \
  MAP(a, b, c, d, CNR_C_LDT_GAIN_VAR_Y1    , LLUT2          , \
            1,    0,     16,      0,    255) \
  MAP(a, b, c, d, CNR_C_LDT_GAIN_VAR_X2    , LLUT2          , \
            1,    0,      0,      0,    255) \
  MAP(a, b, c, d, CNR_C_LDT_GAIN_VAR_X1    , LLUT2          , \
            1,    0,      0,      0,    255) \
  MAP(a, b, c, d, CNR_C_LDT_GAIN_VAR_SP    , LLUT3          , \
            1,    0,      0,   -128,    127) \
  MAP(a, b, c, d, CNR_C_LDT_GAIN_COV_SP    , LLUT3          , \
            1,    0,      0,   -128,    127) \
  MAP(a, b, c, d, CNR_C_STD_V_GAIN         , CBLD           , \
            1,    0,      9,      0,     15) \
  MAP(a, b, c, d, CNR_C_SM_EDGE_STR        , CBLD           , \
            1,    0,      0,      0,      4) \
  MAP(a, b, c, d, CNR_C_SM_EDGE            , CBLD           , \
            1,    0,      0,      0,      3) \
  MAP(a, b, c, d, CNR_C_DITH_V             , CBLD           , \
            1,    0,      8,      0,     63) \
  MAP(a, b, c, d, CNR_C_DITH_U             , CBLD           , \
            1,    0,      8,      0,     63) \
  MAP(a, b, c, d, CNR_SLK_C_GAIN           , CBLD           , \
            1,    0,      4,      4,     15) \
  MAP(a, b, c, d, CNR_C_BLD                , CBLD           , \
            1,    0,     16,      0,     64) \

#endif  // AAA_ISPHAL_SRC_V2_0_ISP_MGR_HELPER_MSYUV_MGR_FW_MSYUV_REGTBL_REGTBL_CNR_H_
