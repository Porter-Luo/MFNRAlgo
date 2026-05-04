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

#ifndef AAA_ISPHAL_SRC_V2_0_ISP_MGR_HELPER_MSYUV_MGR_FW_MSYUV_REGTBL_REGTBL_CCR_H_
#define AAA_ISPHAL_SRC_V2_0_ISP_MGR_HELPER_MSYUV_MGR_FW_MSYUV_REGTBL_REGTBL_CCR_H_

/*MAP(a, b, c, d, RegName                  , GroupName      ,
      SwClass, Type, DefVal, MinVal, MaxVal)*/
#define REGTBL_CCR(MAP, a, b, c, d) \
  MAP(a, b, c, d, CCR_EN                   , CON            , \
            1,    0,      0,      0,      1) \
  MAP(a, b, c, d, CCR_MODE                 , SAT_CTRL       , \
            1,    0,      1,      0,      1) \
  MAP(a, b, c, d, CCR_UV_GAIN_MODE         , CON            , \
            1,    0,      1,      0,      1) \
  MAP(a, b, c, d, CCR_OR_MODE              , CON            , \
            1,    0,      0,      0,      1) \
  MAP(a, b, c, d, CCR_SLK_MODE             , CON            , \
            1,    0,      0,      0,      3) \
  MAP(a, b, c, d, CCR_SLK_LINK             , CON            , \
            1,    0,      1,      0,      1) \
  MAP(a, b, c, d, CCR_Y_CPX3               , CON            , \
            1,    0,    255,      0,    255) \
  MAP(a, b, c, d, CCR_Y_CPX2               , YLUT           , \
            1,    0,     96,      0,    255) \
  MAP(a, b, c, d, CCR_Y_CPX1               , YLUT           , \
            1,    0,     32,      0,    255) \
  MAP(a, b, c, d, CCR_Y_CPY2               , YLUT2          , \
            1,    0,     64,      0,    127) \
  MAP(a, b, c, d, CCR_Y_CPY1               , YLUT           , \
            1,    0,     16,      0,    127) \
  MAP(a, b, c, d, CCR_Y_CPY0               , YLUT2          , \
            1,    0,      0,      0,    127) \
  MAP(a, b, c, d, CCR_Y_SP2                , YLUT2          , \
            1,    0,      0,      0,    127) \
  MAP(a, b, c, d, CCR_Y_SP1                , YLUT           , \
            1,    0,     24,      0,    127) \
  MAP(a, b, c, d, CCR_Y_SP0                , YLUT2          , \
            1,    0,     16,      0,    127) \
  MAP(a, b, c, d, CCR_CEN_V                , SAT_CTRL       , \
            1,    0,      0,    -32,     31) \
  MAP(a, b, c, d, CCR_CEN_U                , SAT_CTRL       , \
            1,    0,      0,    -32,     31) \
  MAP(a, b, c, d, CCR_UV_X3                , UVLUT          , \
            1,    0,    255,      0,    255) \
  MAP(a, b, c, d, CCR_UV_X2                , UVLUT          , \
            1,    0,     37,      0,    255) \
  MAP(a, b, c, d, CCR_UV_X1                , UVLUT          , \
            1,    0,      5,      0,    255) \
  MAP(a, b, c, d, CCR_UV_GAIN2             , CON            , \
            1,    0,      0,      0,     64) \
  MAP(a, b, c, d, CCR_UV_GAIN1             , UVLUT          , \
            1,    0,     64,      0,     64) \
  MAP(a, b, c, d, CCR_UV_GAIN_SP2          , UVLUT_SP       , \
            1,    0,      0,      0,   1023) \
  MAP(a, b, c, d, CCR_UV_GAIN_SP1          , UVLUT_SP       , \
            1,    0,     64,      0,   1023) \
  MAP(a, b, c, d, CCR_HUE_X4               , HUE2           , \
            1,    0,    286,      0,    359) \
  MAP(a, b, c, d, CCR_HUE_X3               , HUE2           , \
            1,    0,    270,      0,    359) \
  MAP(a, b, c, d, CCR_HUE_X2               , HUE1           , \
            1,    0,     16,      0,    359) \
  MAP(a, b, c, d, CCR_HUE_X1               , HUE1           , \
            1,    0,      0,      0,    359) \
  MAP(a, b, c, d, CCR_HUE_GAIN2            , HUE3           , \
            1,    0,      0,      0,     64) \
  MAP(a, b, c, d, CCR_HUE_GAIN1            , HUE3           , \
            1,    0,     64,      0,     64) \
  MAP(a, b, c, d, CCR_HUE_SP2              , HUE3           , \
            1,    0,    127,   -128,    127) \
  MAP(a, b, c, d, CCR_HUE_SP1              , HUE3           , \
            1,    0,   -128,   -128,    127) \
  MAP(a, b, c, d, CCR_SLK_X3               , L4LUT1         , \
            1,    0,    192,      0,    255) \
  MAP(a, b, c, d, CCR_SLK_X2               , L4LUT1         , \
            1,    0,    128,      0,    255) \
  MAP(a, b, c, d, CCR_SLK_X1               , L4LUT1         , \
            1,    0,     64,      0,    255) \
  MAP(a, b, c, d, CCR_SLK_GAIN3            , L4LUT2         , \
            1,    0,     16,      8,     63) \
  MAP(a, b, c, d, CCR_SLK_GAIN2            , L4LUT2         , \
            1,    0,     12,      8,     63) \
  MAP(a, b, c, d, CCR_SLK_GAIN1            , L4LUT2         , \
            1,    0,     10,      8,     63) \
  MAP(a, b, c, d, CCR_SLK_GAIN0            , L4LUT2         , \
            1,    0,      8,      8,     63) \
  MAP(a, b, c, d, CCR_SLK_SP3              , L4LUT3         , \
            1,    0,      2,    -31,     31) \
  MAP(a, b, c, d, CCR_SLK_SP2              , L4LUT3         , \
            1,    0,      2,    -31,     31) \
  MAP(a, b, c, d, CCR_SLK_SP1              , L4LUT3         , \
            1,    0,      1,    -31,     31) \
  MAP(a, b, c, d, CCR_SLK_SP0              , L4LUT3         , \
            1,    0,      1,    -31,     31) \

#endif  // AAA_ISPHAL_SRC_V2_0_ISP_MGR_HELPER_MSYUV_MGR_FW_MSYUV_REGTBL_REGTBL_CCR_H_
