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

#ifndef AAA_ISPHAL_SRC_V2_0_ISP_MGR_HELPER_MSYUV_MGR_FW_MSYUV_REGTBL_REGTBL_EE_H_
#define AAA_ISPHAL_SRC_V2_0_ISP_MGR_HELPER_MSYUV_MGR_FW_MSYUV_REGTBL_REGTBL_EE_H_

/*MAP(a, b, c, d, RegName                  , GroupName      ,
      SwClass, Type, DefVal, MinVal, MaxVal)*/
#define REGTBL_EE(MAP, a, b, c, d) \
  MAP(a, b, c, d, H3_DI_BLND_OFST          , BLND_CTRL_1    , \
            1,    0,      0,      0,    255) \
  MAP(a, b, c, d, H2_DI_BLND_OFST          , BLND_CTRL_1    , \
            1,    0,      0,      0,    255) \
  MAP(a, b, c, d, H1_DI_BLND_OFST          , BLND_CTRL_1    , \
            1,    0,      0,      0,    255) \
  MAP(a, b, c, d, HX_ISO_BLND_RAT          , BLND_CTRL_2    , \
            1,    0,      3,      0,     16) \
  MAP(a, b, c, d, H3_DI_BLND_SL            , BLND_CTRL_2    , \
            1,    0,     12,      0,    255) \
  MAP(a, b, c, d, H2_DI_BLND_SL            , BLND_CTRL_2    , \
            1,    0,     12,      0,    255) \
  MAP(a, b, c, d, H1_DI_BLND_SL            , BLND_CTRL_2    , \
            1,    0,     12,      0,    255) \
  MAP(a, b, c, d, FLT_CORE_TH              , CORE_CTRL      , \
            1,    0,      8,      0,    255) \
  MAP(a, b, c, d, H3_FLT_CORE_TH           , CORE_CTRL      , \
            1,    0,      0,      0,    255) \
  MAP(a, b, c, d, H2_FLT_CORE_TH           , CORE_CTRL      , \
            1,    0,      0,      0,    255) \
  MAP(a, b, c, d, H1_FLT_CORE_TH           , CORE_CTRL      , \
            1,    0,      0,      0,    255) \
  MAP(a, b, c, d, H3_GN                    , GN_CTRL_1      , \
            1,    0,      1,      0,     31) \
  MAP(a, b, c, d, H2_GN                    , GN_CTRL_1      , \
            1,    0,      4,      0,     31) \
  MAP(a, b, c, d, H1_GN                    , GN_CTRL_1      , \
            1,    0,     14,      0,     31) \
  MAP(a, b, c, d, LUMA_MOD_Y6              , GN_CTRL_1      , \
            1,    0,    256,      0,    511) \
  MAP(a, b, c, d, LUMA_MOD_EN              , LUMA_CTRL_1    , \
            1,    0,      0,      0,      1) \
  MAP(a, b, c, d, LUMA_MOD_Y2              , LUMA_CTRL_1    , \
            1,    0,    256,      0,    511) \
  MAP(a, b, c, d, LUMA_MOD_Y1              , LUMA_CTRL_1    , \
            1,    0,    256,      0,    511) \
  MAP(a, b, c, d, LUMA_MOD_Y0              , LUMA_CTRL_1    , \
            1,    0,    256,      0,    511) \
  MAP(a, b, c, d, LUMA_MOD_Y5              , LUMA_CTRL_2    , \
            1,    0,    256,      0,    511) \
  MAP(a, b, c, d, LUMA_MOD_Y4              , LUMA_CTRL_2    , \
            1,    0,    256,      0,    511) \
  MAP(a, b, c, d, LUMA_MOD_Y3              , LUMA_CTRL_2    , \
            1,    0,    256,      0,    511) \
  MAP(a, b, c, d, GLUT_LINK_EN             , LUMA_SLNK_CTRL , \
            1,    0,      0,      0,      1) \
  MAP(a, b, c, d, SLNK_GN_Y2               , LUMA_SLNK_CTRL , \
            1,    0,    255,      0,    511) \
  MAP(a, b, c, d, SLNK_GN_Y1               , LUMA_SLNK_CTRL , \
            1,    0,    255,      0,    511) \
  MAP(a, b, c, d, SLNK_GN_Y0               , LUMA_SLNK_CTRL , \
            1,    0,    255,      0,    511) \
  MAP(a, b, c, d, GLUT_Y1                  , GLUT_CTRL_1    , \
            1,    0,     20,      0,   1023) \
  MAP(a, b, c, d, GLUT_X1                  , GLUT_CTRL_1    , \
            1,    0,     35,      0,    255) \
  MAP(a, b, c, d, GLUT_S1                  , GLUT_CTRL_1    , \
            1,    0,      1,   -128,    127) \
  MAP(a, b, c, d, GLUT_Y2                  , GLUT_CTRL_2    , \
            1,    0,    614,      0,   1023) \
  MAP(a, b, c, d, GLUT_X2                  , GLUT_CTRL_2    , \
            1,    0,     60,      0,    255) \
  MAP(a, b, c, d, GLUT_S2                  , GLUT_CTRL_2    , \
            1,    0,     24,   -128,    127) \
  MAP(a, b, c, d, GLUT_Y3                  , GLUT_CTRL_3    , \
            1,    0,    307,      0,   1023) \
  MAP(a, b, c, d, GLUT_X3                  , GLUT_CTRL_3    , \
            1,    0,    100,      0,    255) \
  MAP(a, b, c, d, GLUT_S3                  , GLUT_CTRL_3    , \
            1,    0,     -8,   -128,    127) \
  MAP(a, b, c, d, GLUT_Y4                  , GLUT_CTRL_4    , \
            1,    0,     41,      0,   1023) \
  MAP(a, b, c, d, GLUT_X4                  , GLUT_CTRL_4    , \
            1,    0,    220,      0,    255) \
  MAP(a, b, c, d, GLUT_S4                  , GLUT_CTRL_4    , \
            1,    0,     -2,   -128,    127) \
  MAP(a, b, c, d, GLUT_SL_DEC_Y            , GLUT_CTRL_5    , \
            1,    0,     32,      0,   1023) \
  MAP(a, b, c, d, GLUT_S5                  , GLUT_CTRL_5    , \
            1,    0,      0,   -128,    127) \
  MAP(a, b, c, d, GLUT_TH_MIN              , GLUT_CTRL_6    , \
            1,    0,      0,      0,    255) \
  MAP(a, b, c, d, GLUT_TH_UND              , GLUT_CTRL_6    , \
            1,    0,    255,      0,    255) \
  MAP(a, b, c, d, GLUT_TH_OVR              , GLUT_CTRL_6    , \
            1,    0,    255,      0,    255) \
  MAP(a, b, c, d, DOT_TH                   , ARTIFACT_CTRL  , \
            1,    0,      6,      0,    255) \
  MAP(a, b, c, d, DOT_REDUC_AMNT           , ARTIFACT_CTRL  , \
            1,    0,    128,      0,    255) \
  MAP(a, b, c, d, OVRSH_CLIP_STR           , ARTIFACT_CTRL  , \
            1,    0,      2,      0,      7) \
  MAP(a, b, c, d, RESP_SMO_STR             , ARTIFACT_CTRL  , \
            1,    0,      7,      0,      7) \
  MAP(a, b, c, d, RESP_CLIP_LUMA_UPB       , CLIP_CTRL      , \
            1,    0,    255,      0,    255) \
  MAP(a, b, c, d, RESP_CLIP_LUMA_LWB       , CLIP_CTRL      , \
            1,    0,      0,      0,    255) \
  MAP(a, b, c, d, RESP_CLIP_LUMA_SPC_TH    , CLIP_CTRL      , \
            1,    0,      0,      0,    255) \
  MAP(a, b, c, d, RESP_CLIP                , CLIP_CTRL      , \
            1,    0,     64,      0,    255) \
  MAP(a, b, c, d, MASTER_GN_POS            , GN_CTRL_2      , \
            1,    0,     16,      0,    255) \
  MAP(a, b, c, d, MASTER_GN_NEG            , GN_CTRL_2      , \
            1,    0,     16,      0,    255) \
  MAP(a, b, c, d, ST_LB                    , ST_CTRL_1      , \
            1,    0,      4,      0,    255) \
  MAP(a, b, c, d, ST_UB                    , ST_CTRL_1      , \
            1,    0,     12,      0,    255) \
  MAP(a, b, c, d, ST_OFST_RESP             , ST_CTRL_2      , \
            1,    0,    100,      0,    255) \
  MAP(a, b, c, d, ST_SL_RESP               , ST_CTRL_2      , \
            1,    0,     16,      0,    255) \
  MAP(a, b, c, d, ST_OFST_CE               , ST_CTRL_2      , \
            1,    0,    100,      0,    255) \
  MAP(a, b, c, d, ST_SL_CE                 , ST_CTRL_2      , \
            1,    0,     16,      0,    255) \
  MAP(a, b, c, d, CHR_MAXI                 , CE_CTRL        , \
            1,    0,      2,      0,      3) \
  MAP(a, b, c, d, CHR_MINI                 , CE_CTRL        , \
            1,    0,      2,      0,      3) \
  MAP(a, b, c, d, CHR_CNTST_LV             , CE_CTRL        , \
            1,    0,      3,      0,      7) \
  MAP(a, b, c, d, LUMA_MAXI                , CE_CTRL        , \
            1,    0,      2,      0,      7) \
  MAP(a, b, c, d, LUMA_MINI                , CE_CTRL        , \
            1,    0,      2,      0,      7) \
  MAP(a, b, c, d, LUMA_CNTST_LV            , CE_CTRL        , \
            1,    0,      3,      0,      7) \
  MAP(a, b, c, d, LUMA_LMT_DIFF            , CE_CTRL        , \
            1,    0,    255,      0,    255) \
  MAP(a, b, c, d, CE_SLMOD_Y2              , CE_SL_CTRL     , \
            1,    0,      5,     -7,      7) \
  MAP(a, b, c, d, CE_SLMOD_Y1              , CE_SL_CTRL     , \
            1,    0,      3,     -7,      7) \
  MAP(a, b, c, d, CE_SLMOD_EN              , CE_SL_CTRL     , \
            1,    0,      0,      0,      1) \
  MAP(a, b, c, d, CBOOST_EN                , CBOOST_CTRL_1  , \
            1,    0,      1,      0,      1) \
  MAP(a, b, c, d, PBC_EN                   , PBC1_CTRL_0    , \
            1,    0,      0,      0,      1) \

#endif  // AAA_ISPHAL_SRC_V2_0_ISP_MGR_HELPER_MSYUV_MGR_FW_MSYUV_REGTBL_REGTBL_EE_H_
