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

#ifndef AAA_ISPHAL_SRC_V2_0_ISP_MGR_HELPER_MSYUV_MGR_FW_MSYUV_REGTBL_REGTBL_MSYUV_MSEE_H_
#define AAA_ISPHAL_SRC_V2_0_ISP_MGR_HELPER_MSYUV_MGR_FW_MSYUV_REGTBL_REGTBL_MSYUV_MSEE_H_

/*MAP(a, b, c, d, RegName                  , GroupName      ,
      SwClass, Type, DefVal, MinVal, MaxVal)*/
#define REGTBL_MSYUV_MSEE_F0(MAP, a, b, c, d) \
  MAP(a, b, c, d, RSV1                     , RSV1           , \
            1,    0,      0,      0, 2147483647) \
  MAP(a, b, c, d, RSV2                     , RSV2           , \
            1,    0,      0,      0, 2147483647) \

/*MAP(a, b, c, d, RegName                  , GroupName      ,
      SwClass, Type, DefVal, MinVal, MaxVal)*/
#define REGTBL_MSYUV_MSEE_F1(MAP, a, b, c, d) \
  MAP(a, b, c, d, DI_BLND_OFST             , BLND           , \
            1,    0,      0,      0,    255) \
  MAP(a, b, c, d, DI_BLND_SL               , BLND           , \
            1,    0,     12,      0,    255) \
  MAP(a, b, c, d, ISO_BLND_RAT             , BLND           , \
            1,    0,      3,      0,     16) \
  MAP(a, b, c, d, FLT_CORE_TH              , CORE           , \
            1,    0,      0,      0,    255) \
  MAP(a, b, c, d, H1_GN                    , GN1            , \
            1,    0,      0,      0,     31) \
  MAP(a, b, c, d, H2_GN                    , GN1            , \
            1,    0,      0,      0,     31) \
  MAP(a, b, c, d, H3_GN                    , GN1            , \
            1,    0,      0,      0,     31) \
  MAP(a, b, c, d, LUMA_MOD_EN              , LUMA1          , \
            1,    0,      0,      0,      1) \
  MAP(a, b, c, d, LUMA_MOD_Y0              , LUMA1          , \
            1,    0,    256,      0,    511) \
  MAP(a, b, c, d, LUMA_MOD_Y1              , LUMA1          , \
            1,    0,    256,      0,    511) \
  MAP(a, b, c, d, LUMA_MOD_Y2              , LUMA1          , \
            1,    0,    256,      0,    511) \
  MAP(a, b, c, d, LUMA_MOD_Y3              , LUMA2          , \
            1,    0,    256,      0,    511) \
  MAP(a, b, c, d, LUMA_MOD_Y4              , LUMA2          , \
            1,    0,    256,      0,    511) \
  MAP(a, b, c, d, LUMA_MOD_Y5              , LUMA2          , \
            1,    0,    256,      0,    511) \
  MAP(a, b, c, d, LUMA_MOD_Y6              , LUMA3          , \
            1,    0,    256,      0,    511) \
  MAP(a, b, c, d, GLUT_X1                  , GLUT1          , \
            1,    0,     35,      0,    255) \
  MAP(a, b, c, d, GLUT_X2                  , GLUT1          , \
            1,    0,     60,      0,    255) \
  MAP(a, b, c, d, GLUT_X3                  , GLUT1          , \
            1,    0,    100,      0,    255) \
  MAP(a, b, c, d, GLUT_X4                  , GLUT1          , \
            1,    0,    220,      0,    255) \
  MAP(a, b, c, d, GLUT_Y1                  , GLUT2          , \
            1,    0,    256,      0,   1023) \
  MAP(a, b, c, d, GLUT_Y2                  , GLUT2          , \
            1,    0,    256,      0,   1023) \
  MAP(a, b, c, d, GLUT_Y3                  , GLUT2          , \
            1,    0,    256,      0,   1023) \
  MAP(a, b, c, d, GLUT_Y4                  , GLUT3          , \
            1,    0,    256,      0,   1023) \
  MAP(a, b, c, d, GLUT_Y5                  , GLUT3          , \
            1,    0,    256,      0,   1023) \
  MAP(a, b, c, d, DOT_TH                   , ARTIFACT       , \
            1,    0,    255,      0,    255) \
  MAP(a, b, c, d, DOT_REDUC_AMNT           , ARTIFACT       , \
            1,    0,      0,      0,    255) \
  MAP(a, b, c, d, OVRSH_CLIP_STR           , ARTIFACT       , \
            1,    0,      2,      0,      7) \
  MAP(a, b, c, d, RESP_SMO_STR             , ARTIFACT       , \
            1,    0,      7,      0,      7) \
  MAP(a, b, c, d, RESP_CLIP_LUMA_UPB       , CLIP           , \
            1,    0,    255,      0,    255) \
  MAP(a, b, c, d, RESP_CLIP_LUMA_LWB       , CLIP           , \
            1,    0,      0,      0,    255) \
  MAP(a, b, c, d, RESP_CLIP_LUMA_SPC_TH    , CLIP           , \
            1,    0,      0,      0,    255) \
  MAP(a, b, c, d, RESP_CLIP                , CLIP           , \
            1,    0,    255,      0,    255) \
  MAP(a, b, c, d, MASTER_GN_POS            , GN2            , \
            1,    0,     16,      0,    255) \
  MAP(a, b, c, d, MASTER_GN_NEG            , GN2            , \
            1,    0,     16,      0,    255) \
  MAP(a, b, c, d, ST_LB                    , ST             , \
            1,    0,      4,      0,    255) \
  MAP(a, b, c, d, ST_UB                    , ST             , \
            1,    0,     12,      0,    255) \
  MAP(a, b, c, d, ST_OFST_RESP             , ST             , \
            1,    0,    100,      0,    255) \
  MAP(a, b, c, d, ST_SL_RESP               , ST             , \
            1,    0,     16,      0,    255) \
  MAP(a, b, c, d, RSV1                     , RSV1           , \
            1,    0,      0,      0, 2147483647) \
  MAP(a, b, c, d, RSV2                     , RSV2           , \
            1,    0,      0,      0, 2147483647) \

/*MAP(a, b, c, d, RegName                  , GroupName      ,
      SwClass, Type, DefVal, MinVal, MaxVal)*/
#define REGTBL_MSYUV_MSEE_F2(MAP, a, b, c, d) \
  MAP(a, b, c, d, DI_BLND_OFST             , BLND           , \
            1,    0,      0,      0,    255) \
  MAP(a, b, c, d, DI_BLND_SL               , BLND           , \
            1,    0,     12,      0,    255) \
  MAP(a, b, c, d, ISO_BLND_RAT             , BLND           , \
            1,    0,      3,      0,     16) \
  MAP(a, b, c, d, FLT_CORE_TH              , CORE           , \
            1,    0,      0,      0,    255) \
  MAP(a, b, c, d, H1_GN                    , GN1            , \
            1,    0,      0,      0,     31) \
  MAP(a, b, c, d, H2_GN                    , GN1            , \
            1,    0,      0,      0,     31) \
  MAP(a, b, c, d, H3_GN                    , GN1            , \
            1,    0,      0,      0,     31) \
  MAP(a, b, c, d, LUMA_MOD_EN              , LUMA1          , \
            1,    0,      0,      0,      1) \
  MAP(a, b, c, d, GLUT_X1                  , GLUT1          , \
            1,    0,     35,      0,    255) \
  MAP(a, b, c, d, GLUT_X2                  , GLUT1          , \
            1,    0,     60,      0,    255) \
  MAP(a, b, c, d, GLUT_X3                  , GLUT1          , \
            1,    0,    100,      0,    255) \
  MAP(a, b, c, d, GLUT_X4                  , GLUT1          , \
            1,    0,    220,      0,    255) \
  MAP(a, b, c, d, GLUT_Y1                  , GLUT2          , \
            1,    0,    256,      0,   1023) \
  MAP(a, b, c, d, GLUT_Y2                  , GLUT2          , \
            1,    0,    256,      0,   1023) \
  MAP(a, b, c, d, GLUT_Y3                  , GLUT2          , \
            1,    0,    256,      0,   1023) \
  MAP(a, b, c, d, GLUT_Y4                  , GLUT3          , \
            1,    0,    256,      0,   1023) \
  MAP(a, b, c, d, GLUT_Y5                  , GLUT3          , \
            1,    0,    256,      0,   1023) \
  MAP(a, b, c, d, DOT_TH                   , ARTIFACT       , \
            1,    0,    255,      0,    255) \
  MAP(a, b, c, d, DOT_REDUC_AMNT           , ARTIFACT       , \
            1,    0,      0,      0,    255) \
  MAP(a, b, c, d, OVRSH_CLIP_STR           , ARTIFACT       , \
            1,    0,      2,      0,      7) \
  MAP(a, b, c, d, RESP_SMO_STR             , ARTIFACT       , \
            1,    0,      7,      0,      7) \
  MAP(a, b, c, d, RESP_CLIP_LUMA_UPB       , CLIP           , \
            1,    0,    255,      0,    255) \
  MAP(a, b, c, d, RESP_CLIP_LUMA_LWB       , CLIP           , \
            1,    0,      0,      0,    255) \
  MAP(a, b, c, d, RESP_CLIP_LUMA_SPC_TH    , CLIP           , \
            1,    0,      0,      0,    255) \
  MAP(a, b, c, d, RESP_CLIP                , CLIP           , \
            1,    0,    255,      0,    255) \
  MAP(a, b, c, d, MASTER_GN_POS            , GN2            , \
            1,    0,     16,      0,    255) \
  MAP(a, b, c, d, MASTER_GN_NEG            , GN2            , \
            1,    0,     16,      0,    255) \
  MAP(a, b, c, d, ST_LB                    , ST             , \
            1,    0,      4,      0,    255) \
  MAP(a, b, c, d, ST_UB                    , ST             , \
            1,    0,     12,      0,    255) \
  MAP(a, b, c, d, ST_OFST_RESP             , ST             , \
            1,    0,    100,      0,    255) \
  MAP(a, b, c, d, ST_SL_RESP               , ST             , \
            1,    0,     16,      0,    255) \
  MAP(a, b, c, d, RSV1                     , RSV1           , \
            1,    0,      0,      0, 2147483647) \
  MAP(a, b, c, d, RSV2                     , RSV2           , \
            1,    0,      0,      0, 2147483647) \

/*MAP(a, b, c, d, RegName                  , GroupName      ,
      SwClass, Type, DefVal, MinVal, MaxVal)*/
#define REGTBL_MSYUV_MSEE_F3(MAP, a, b, c, d) \
  MAP(a, b, c, d, DI_BLND_OFST             , BLND           , \
            1,    0,      0,      0,    255) \
  MAP(a, b, c, d, DI_BLND_SL               , BLND           , \
            1,    0,     12,      0,    255) \
  MAP(a, b, c, d, ISO_BLND_RAT             , BLND           , \
            1,    0,      3,      0,     16) \
  MAP(a, b, c, d, FLT_CORE_TH              , CORE           , \
            1,    0,      0,      0,    255) \
  MAP(a, b, c, d, H1_GN                    , GN1            , \
            1,    0,      0,      0,     31) \
  MAP(a, b, c, d, H2_GN                    , GN1            , \
            1,    0,      0,      0,     31) \
  MAP(a, b, c, d, H3_GN                    , GN1            , \
            1,    0,      0,      0,     31) \
  MAP(a, b, c, d, LUMA_MOD_EN              , LUMA1          , \
            1,    0,      0,      0,      1) \
  MAP(a, b, c, d, GLUT_X1                  , GLUT1          , \
            1,    0,     35,      0,    255) \
  MAP(a, b, c, d, GLUT_X2                  , GLUT1          , \
            1,    0,     60,      0,    255) \
  MAP(a, b, c, d, GLUT_X3                  , GLUT1          , \
            1,    0,    100,      0,    255) \
  MAP(a, b, c, d, GLUT_X4                  , GLUT1          , \
            1,    0,    220,      0,    255) \
  MAP(a, b, c, d, GLUT_Y1                  , GLUT2          , \
            1,    0,    256,      0,   1023) \
  MAP(a, b, c, d, GLUT_Y2                  , GLUT2          , \
            1,    0,    256,      0,   1023) \
  MAP(a, b, c, d, GLUT_Y3                  , GLUT2          , \
            1,    0,    256,      0,   1023) \
  MAP(a, b, c, d, GLUT_Y4                  , GLUT3          , \
            1,    0,    256,      0,   1023) \
  MAP(a, b, c, d, GLUT_Y5                  , GLUT3          , \
            1,    0,    256,      0,   1023) \
  MAP(a, b, c, d, DOT_TH                   , ARTIFACT       , \
            1,    0,    255,      0,    255) \
  MAP(a, b, c, d, DOT_REDUC_AMNT           , ARTIFACT       , \
            1,    0,      0,      0,    255) \
  MAP(a, b, c, d, OVRSH_CLIP_STR           , ARTIFACT       , \
            1,    0,      2,      0,      7) \
  MAP(a, b, c, d, RESP_SMO_STR             , ARTIFACT       , \
            1,    0,      7,      0,      7) \
  MAP(a, b, c, d, RESP_CLIP_LUMA_UPB       , CLIP           , \
            1,    0,    255,      0,    255) \
  MAP(a, b, c, d, RESP_CLIP_LUMA_LWB       , CLIP           , \
            1,    0,      0,      0,    255) \
  MAP(a, b, c, d, RESP_CLIP_LUMA_SPC_TH    , CLIP           , \
            1,    0,      0,      0,    255) \
  MAP(a, b, c, d, RESP_CLIP                , CLIP           , \
            1,    0,    255,      0,    255) \
  MAP(a, b, c, d, MASTER_GN_POS            , GN2            , \
            1,    0,     16,      0,    255) \
  MAP(a, b, c, d, MASTER_GN_NEG            , GN2            , \
            1,    0,     16,      0,    255) \
  MAP(a, b, c, d, ST_LB                    , ST             , \
            1,    0,      4,      0,    255) \
  MAP(a, b, c, d, ST_UB                    , ST             , \
            1,    0,     12,      0,    255) \
  MAP(a, b, c, d, ST_OFST_RESP             , ST             , \
            1,    0,    100,      0,    255) \
  MAP(a, b, c, d, ST_SL_RESP               , ST             , \
            1,    0,     16,      0,    255) \
  MAP(a, b, c, d, RSV1                     , RSV1           , \
            1,    0,      0,      0, 2147483647) \
  MAP(a, b, c, d, RSV2                     , RSV2           , \
            1,    0,      0,      0, 2147483647) \

/*MAP(a, b, c, d, RegName                  , GroupName      ,
      SwClass, Type, DefVal, MinVal, MaxVal)*/
#define REGTBL_MSYUV_MSEE_F4(MAP, a, b, c, d) \
  MAP(a, b, c, d, DI_BLND_OFST             , BLND           , \
            1,    0,      0,      0,    255) \
  MAP(a, b, c, d, DI_BLND_SL               , BLND           , \
            1,    0,     12,      0,    255) \
  MAP(a, b, c, d, ISO_BLND_RAT             , BLND           , \
            1,    0,      3,      0,     16) \
  MAP(a, b, c, d, FLT_CORE_TH              , CORE           , \
            1,    0,      0,      0,    255) \
  MAP(a, b, c, d, H1_GN                    , GN1            , \
            1,    0,      0,      0,     31) \
  MAP(a, b, c, d, H2_GN                    , GN1            , \
            1,    0,      0,      0,     31) \
  MAP(a, b, c, d, H3_GN                    , GN1            , \
            1,    0,      0,      0,     31) \
  MAP(a, b, c, d, LUMA_MOD_EN              , LUMA1          , \
            1,    0,      0,      0,      1) \
  MAP(a, b, c, d, GLUT_X1                  , GLUT1          , \
            1,    0,     35,      0,    255) \
  MAP(a, b, c, d, GLUT_X2                  , GLUT1          , \
            1,    0,     60,      0,    255) \
  MAP(a, b, c, d, GLUT_X3                  , GLUT1          , \
            1,    0,    100,      0,    255) \
  MAP(a, b, c, d, GLUT_X4                  , GLUT1          , \
            1,    0,    220,      0,    255) \
  MAP(a, b, c, d, GLUT_Y1                  , GLUT2          , \
            1,    0,    256,      0,   1023) \
  MAP(a, b, c, d, GLUT_Y2                  , GLUT2          , \
            1,    0,    256,      0,   1023) \
  MAP(a, b, c, d, GLUT_Y3                  , GLUT2          , \
            1,    0,    256,      0,   1023) \
  MAP(a, b, c, d, GLUT_Y4                  , GLUT3          , \
            1,    0,    256,      0,   1023) \
  MAP(a, b, c, d, GLUT_Y5                  , GLUT3          , \
            1,    0,    256,      0,   1023) \
  MAP(a, b, c, d, DOT_TH                   , ARTIFACT       , \
            1,    0,    255,      0,    255) \
  MAP(a, b, c, d, DOT_REDUC_AMNT           , ARTIFACT       , \
            1,    0,      0,      0,    255) \
  MAP(a, b, c, d, OVRSH_CLIP_STR           , ARTIFACT       , \
            1,    0,      2,      0,      7) \
  MAP(a, b, c, d, RESP_SMO_STR             , ARTIFACT       , \
            1,    0,      7,      0,      7) \
  MAP(a, b, c, d, RESP_CLIP_LUMA_UPB       , CLIP           , \
            1,    0,    255,      0,    255) \
  MAP(a, b, c, d, RESP_CLIP_LUMA_LWB       , CLIP           , \
            1,    0,      0,      0,    255) \
  MAP(a, b, c, d, RESP_CLIP_LUMA_SPC_TH    , CLIP           , \
            1,    0,      0,      0,    255) \
  MAP(a, b, c, d, RESP_CLIP                , CLIP           , \
            1,    0,    255,      0,    255) \
  MAP(a, b, c, d, MASTER_GN_POS            , GN2            , \
            1,    0,     16,      0,    255) \
  MAP(a, b, c, d, MASTER_GN_NEG            , GN2            , \
            1,    0,     16,      0,    255) \
  MAP(a, b, c, d, ST_LB                    , ST             , \
            1,    0,      4,      0,    255) \
  MAP(a, b, c, d, ST_UB                    , ST             , \
            1,    0,     12,      0,    255) \
  MAP(a, b, c, d, ST_OFST_RESP             , ST             , \
            1,    0,    100,      0,    255) \
  MAP(a, b, c, d, ST_SL_RESP               , ST             , \
            1,    0,     16,      0,    255) \
  MAP(a, b, c, d, RSV1                     , RSV1           , \
            1,    0,      0,      0, 2147483647) \
  MAP(a, b, c, d, RSV2                     , RSV2           , \
            1,    0,      0,      0, 2147483647) \

/*MAP(a, b, c, d, RegName                  , GroupName      ,
      SwClass, Type, DefVal, MinVal, MaxVal)*/
#define REGTBL_MSYUV_MSEE_F5(MAP, a, b, c, d) \
  MAP(a, b, c, d, DI_BLND_OFST             , BLND           , \
            1,    0,      0,      0,    255) \
  MAP(a, b, c, d, DI_BLND_SL               , BLND           , \
            1,    0,     12,      0,    255) \
  MAP(a, b, c, d, ISO_BLND_RAT             , BLND           , \
            1,    0,      3,      0,     16) \
  MAP(a, b, c, d, FLT_CORE_TH              , CORE           , \
            1,    0,      0,      0,    255) \
  MAP(a, b, c, d, H1_GN                    , GN1            , \
            1,    0,      0,      0,     31) \
  MAP(a, b, c, d, H2_GN                    , GN1            , \
            1,    0,      0,      0,     31) \
  MAP(a, b, c, d, H3_GN                    , GN1            , \
            1,    0,      0,      0,     31) \
  MAP(a, b, c, d, LUMA_MOD_EN              , LUMA1          , \
            1,    0,      0,      0,      1) \
  MAP(a, b, c, d, GLUT_X1                  , GLUT1          , \
            1,    0,     35,      0,    255) \
  MAP(a, b, c, d, GLUT_X2                  , GLUT1          , \
            1,    0,     60,      0,    255) \
  MAP(a, b, c, d, GLUT_X3                  , GLUT1          , \
            1,    0,    100,      0,    255) \
  MAP(a, b, c, d, GLUT_X4                  , GLUT1          , \
            1,    0,    220,      0,    255) \
  MAP(a, b, c, d, GLUT_Y1                  , GLUT2          , \
            1,    0,    256,      0,   1023) \
  MAP(a, b, c, d, GLUT_Y2                  , GLUT2          , \
            1,    0,    256,      0,   1023) \
  MAP(a, b, c, d, GLUT_Y3                  , GLUT2          , \
            1,    0,    256,      0,   1023) \
  MAP(a, b, c, d, GLUT_Y4                  , GLUT3          , \
            1,    0,    256,      0,   1023) \
  MAP(a, b, c, d, GLUT_Y5                  , GLUT3          , \
            1,    0,    256,      0,   1023) \
  MAP(a, b, c, d, DOT_TH                   , ARTIFACT       , \
            1,    0,    255,      0,    255) \
  MAP(a, b, c, d, DOT_REDUC_AMNT           , ARTIFACT       , \
            1,    0,      0,      0,    255) \
  MAP(a, b, c, d, OVRSH_CLIP_STR           , ARTIFACT       , \
            1,    0,      2,      0,      7) \
  MAP(a, b, c, d, RESP_SMO_STR             , ARTIFACT       , \
            1,    0,      7,      0,      7) \
  MAP(a, b, c, d, RESP_CLIP_LUMA_UPB       , CLIP           , \
            1,    0,    255,      0,    255) \
  MAP(a, b, c, d, RESP_CLIP_LUMA_LWB       , CLIP           , \
            1,    0,      0,      0,    255) \
  MAP(a, b, c, d, RESP_CLIP_LUMA_SPC_TH    , CLIP           , \
            1,    0,      0,      0,    255) \
  MAP(a, b, c, d, RESP_CLIP                , CLIP           , \
            1,    0,    255,      0,    255) \
  MAP(a, b, c, d, MASTER_GN_POS            , GN2            , \
            1,    0,     16,      0,    255) \
  MAP(a, b, c, d, MASTER_GN_NEG            , GN2            , \
            1,    0,     16,      0,    255) \
  MAP(a, b, c, d, ST_LB                    , ST             , \
            1,    0,      4,      0,    255) \
  MAP(a, b, c, d, ST_UB                    , ST             , \
            1,    0,     12,      0,    255) \
  MAP(a, b, c, d, ST_OFST_RESP             , ST             , \
            1,    0,    100,      0,    255) \
  MAP(a, b, c, d, ST_SL_RESP               , ST             , \
            1,    0,     16,      0,    255) \
  MAP(a, b, c, d, RSV1                     , RSV1           , \
            1,    0,      0,      0, 2147483647) \
  MAP(a, b, c, d, RSV2                     , RSV2           , \
            1,    0,      0,      0, 2147483647) \

#endif  // AAA_ISPHAL_SRC_V2_0_ISP_MGR_HELPER_MSYUV_MGR_FW_MSYUV_REGTBL_REGTBL_MSYUV_MSEE_H_
