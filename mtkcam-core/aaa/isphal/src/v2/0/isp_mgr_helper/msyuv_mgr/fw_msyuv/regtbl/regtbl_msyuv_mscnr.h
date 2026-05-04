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

#ifndef AAA_ISPHAL_SRC_V2_0_ISP_MGR_HELPER_MSYUV_MGR_FW_MSYUV_REGTBL_REGTBL_MSYUV_MSCNR_H_
#define AAA_ISPHAL_SRC_V2_0_ISP_MGR_HELPER_MSYUV_MGR_FW_MSYUV_REGTBL_REGTBL_MSYUV_MSCNR_H_

/*MAP(a, b, c, d, RegName                  , GroupName      ,
      SwClass, Type, DefVal, MinVal, MaxVal)*/
#define REGTBL_MSYUV_MSCNR_F0(MAP, a, b, c, d) \
  MAP(a, b, c, d, RSV1                     , RSV1           , \
            1,    0,      0,      0, 2147483647) \
  MAP(a, b, c, d, RSV2                     , RSV2           , \
            1,    0,      0,      0, 2147483647) \

/*MAP(a, b, c, d, RegName                  , GroupName      ,
      SwClass, Type, DefVal, MinVal, MaxVal)*/
#define REGTBL_MSYUV_MSCNR_F1(MAP, a, b, c, d) \
  MAP(a, b, c, d, ENC                      , CTRL           , \
            1,    0,      1,      0,      1) \
  MAP(a, b, c, d, Y_CPX1                   , Y_GAIN1        , \
            1,    0,     40,      0,    255) \
  MAP(a, b, c, d, Y_CPX2                   , Y_GAIN1        , \
            1,    0,    120,      0,    255) \
  MAP(a, b, c, d, Y_CPX3                   , Y_GAIN1        , \
            1,    0,    160,      0,    255) \
  MAP(a, b, c, d, Y_SCALE_CPY0             , Y_GAIN2        , \
            1,    0,     16,      0,     16) \
  MAP(a, b, c, d, Y_SCALE_CPY1             , Y_GAIN2        , \
            1,    0,     16,      0,     16) \
  MAP(a, b, c, d, Y_SCALE_CPY2             , Y_GAIN2        , \
            1,    0,     16,      0,     16) \
  MAP(a, b, c, d, Y_SCALE_CPY3             , Y_GAIN2        , \
            1,    0,     16,      0,     16) \
  MAP(a, b, c, d, Y_SCALE_SP3              , Y_GAIN2        , \
            1,    0,      0,    -15,     15) \
  MAP(a, b, c, d, SLK_STR                  , SLK            , \
            1,    0,     16,      0,     64) \
  MAP(a, b, c, d, C_STD                    , STD1           , \
            1,    0,      0,      0,   2047) \
  MAP(a, b, c, d, C_REF_Y_STD              , STD2           , \
            1,    0,   1980,      0,   2047) \
  MAP(a, b, c, d, C_REF_Y_EDGE_STD         , STD2           , \
            1,    0,   1980,      0,   2047) \
  MAP(a, b, c, d, C_LDT_GAIN_COV_X1        , LDT_GAIN1      , \
            1,    0,      0,      0,    255) \
  MAP(a, b, c, d, C_LDT_GAIN_COV_X2        , LDT_GAIN1      , \
            1,    0,      0,      0,    255) \
  MAP(a, b, c, d, C_LDT_GAIN_COV_Y1        , LDT_GAIN1      , \
            1,    0,     16,      0,    255) \
  MAP(a, b, c, d, C_LDT_GAIN_COV_Y2        , LDT_GAIN1      , \
            1,    0,     16,      0,    255) \
  MAP(a, b, c, d, C_LDT_GAIN_VAR_X1        , LDT_GAIN2      , \
            1,    0,      0,      0,    255) \
  MAP(a, b, c, d, C_LDT_GAIN_VAR_X2        , LDT_GAIN2      , \
            1,    0,      0,      0,    255) \
  MAP(a, b, c, d, C_LDT_GAIN_VAR_Y1        , LDT_GAIN2      , \
            1,    0,     16,      0,    255) \
  MAP(a, b, c, d, C_LDT_GAIN_VAR_Y2        , LDT_GAIN2      , \
            1,    0,     16,      0,    255) \
  MAP(a, b, c, d, C_SM_EDGE                , SM_EDGE        , \
            1,    0,      0,      0,      3) \
  MAP(a, b, c, d, C_SM_EDGE_STR            , SM_EDGE        , \
            1,    0,      0,      0,      4) \
  MAP(a, b, c, d, C_BLD                    , POST           , \
            1,    0,      0,      0,     64) \
  MAP(a, b, c, d, C_DITH                   , POST           , \
            1,    0,      0,      0,     63) \
  MAP(a, b, c, d, RSV1                     , RSV1           , \
            1,    0,      0,      0, 2147483647) \
  MAP(a, b, c, d, RSV2                     , RSV2           , \
            1,    0,      0,      0, 2147483647) \

/*MAP(a, b, c, d, RegName                  , GroupName      ,
      SwClass, Type, DefVal, MinVal, MaxVal)*/
#define REGTBL_MSYUV_MSCNR_F2(MAP, a, b, c, d) \
  MAP(a, b, c, d, ENC                      , CTRL           , \
            1,    0,      1,      0,      1) \
  MAP(a, b, c, d, SLK_STR                  , SLK            , \
            1,    0,     16,      0,     64) \
  MAP(a, b, c, d, C_STD                    , STD1           , \
            1,    0,      0,      0,   2047) \
  MAP(a, b, c, d, C_REF_Y_STD              , STD2           , \
            1,    0,   1980,      0,   2047) \
  MAP(a, b, c, d, C_REF_Y_EDGE_STD         , STD2           , \
            1,    0,   1980,      0,   2047) \
  MAP(a, b, c, d, C_BLD                    , POST           , \
            1,    0,      0,      0,     64) \
  MAP(a, b, c, d, C_DITH                   , POST           , \
            1,    0,      0,      0,     63) \
  MAP(a, b, c, d, RSV1                     , RSV1           , \
            1,    0,      0,      0, 2147483647) \
  MAP(a, b, c, d, RSV2                     , RSV2           , \
            1,    0,      0,      0, 2147483647) \

/*MAP(a, b, c, d, RegName                  , GroupName      ,
      SwClass, Type, DefVal, MinVal, MaxVal)*/
#define REGTBL_MSYUV_MSCNR_F3(MAP, a, b, c, d) \
  MAP(a, b, c, d, ENC                      , CTRL           , \
            1,    0,      1,      0,      1) \
  MAP(a, b, c, d, SLK_STR                  , SLK            , \
            1,    0,     16,      0,     64) \
  MAP(a, b, c, d, C_STD                    , STD1           , \
            1,    0,      0,      0,   2047) \
  MAP(a, b, c, d, C_REF_Y_STD              , STD2           , \
            1,    0,   1980,      0,   2047) \
  MAP(a, b, c, d, C_REF_Y_EDGE_STD         , STD2           , \
            1,    0,   1980,      0,   2047) \
  MAP(a, b, c, d, C_BLD                    , POST           , \
            1,    0,      0,      0,     64) \
  MAP(a, b, c, d, C_DITH                   , POST           , \
            1,    0,      0,      0,     63) \
  MAP(a, b, c, d, RSV1                     , RSV1           , \
            1,    0,      0,      0, 2147483647) \
  MAP(a, b, c, d, RSV2                     , RSV2           , \
            1,    0,      0,      0, 2147483647) \

/*MAP(a, b, c, d, RegName                  , GroupName      ,
      SwClass, Type, DefVal, MinVal, MaxVal)*/
#define REGTBL_MSYUV_MSCNR_F4(MAP, a, b, c, d) \
  MAP(a, b, c, d, ENC                      , CTRL           , \
            1,    0,      1,      0,      1) \
  MAP(a, b, c, d, SLK_STR                  , SLK            , \
            1,    0,     16,      0,     64) \
  MAP(a, b, c, d, C_STD                    , STD1           , \
            1,    0,      0,      0,   2047) \
  MAP(a, b, c, d, C_REF_Y_STD              , STD2           , \
            1,    0,   1980,      0,   2047) \
  MAP(a, b, c, d, C_REF_Y_EDGE_STD         , STD2           , \
            1,    0,   1980,      0,   2047) \
  MAP(a, b, c, d, C_BLD                    , POST           , \
            1,    0,      0,      0,     64) \
  MAP(a, b, c, d, C_DITH                   , POST           , \
            1,    0,      0,      0,     63) \
  MAP(a, b, c, d, RSV1                     , RSV1           , \
            1,    0,      0,      0, 2147483647) \
  MAP(a, b, c, d, RSV2                     , RSV2           , \
            1,    0,      0,      0, 2147483647) \

/*MAP(a, b, c, d, RegName                  , GroupName      ,
      SwClass, Type, DefVal, MinVal, MaxVal)*/
#define REGTBL_MSYUV_MSCNR_F5(MAP, a, b, c, d) \
  MAP(a, b, c, d, ENC                      , CTRL           , \
            1,    0,      1,      0,      1) \
  MAP(a, b, c, d, SLK_STR                  , SLK            , \
            1,    0,     16,      0,     64) \
  MAP(a, b, c, d, C_STD                    , STD1           , \
            1,    0,      0,      0,   2047) \
  MAP(a, b, c, d, C_REF_Y_STD              , STD2           , \
            1,    0,   1980,      0,   2047) \
  MAP(a, b, c, d, C_REF_Y_EDGE_STD         , STD2           , \
            1,    0,   1980,      0,   2047) \
  MAP(a, b, c, d, C_BLD                    , POST           , \
            1,    0,      0,      0,     64) \
  MAP(a, b, c, d, C_DITH                   , POST           , \
            1,    0,      0,      0,     63) \
  MAP(a, b, c, d, RSV1                     , RSV1           , \
            1,    0,      0,      0, 2147483647) \
  MAP(a, b, c, d, RSV2                     , RSV2           , \
            1,    0,      0,      0, 2147483647) \

#endif  // AAA_ISPHAL_SRC_V2_0_ISP_MGR_HELPER_MSYUV_MGR_FW_MSYUV_REGTBL_REGTBL_MSYUV_MSCNR_H_
