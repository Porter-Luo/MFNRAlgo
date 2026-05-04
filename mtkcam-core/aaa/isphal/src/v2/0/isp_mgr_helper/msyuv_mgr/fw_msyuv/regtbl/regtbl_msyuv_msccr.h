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

#ifndef AAA_ISPHAL_SRC_V2_0_ISP_MGR_HELPER_MSYUV_MGR_FW_MSYUV_REGTBL_REGTBL_MSYUV_MSCCR_H_
#define AAA_ISPHAL_SRC_V2_0_ISP_MGR_HELPER_MSYUV_MGR_FW_MSYUV_REGTBL_REGTBL_MSYUV_MSCCR_H_

/*MAP(a, b, c, d, RegName                  , GroupName      ,
      SwClass, Type, DefVal, MinVal, MaxVal)*/
#define REGTBL_MSYUV_MSCCR_F0(MAP, a, b, c, d) \

/*MAP(a, b, c, d, RegName                  , GroupName      ,
      SwClass, Type, DefVal, MinVal, MaxVal)*/
#define REGTBL_MSYUV_MSCCR_F1(MAP, a, b, c, d) \
  MAP(a, b, c, d, EN                       , CTRL           , \
            1,    0,      0,      0,      1) \
  MAP(a, b, c, d, CEN_U                    , CEN            , \
            1,    0,      0,    -32,     31) \
  MAP(a, b, c, d, CEN_V                    , CEN            , \
            1,    0,      0,    -32,     31) \
  MAP(a, b, c, d, Y_CPX1                   , Y_GAIN1        , \
            1,    0,     32,      0,    255) \
  MAP(a, b, c, d, Y_CPX2                   , Y_GAIN1        , \
            1,    0,     96,      0,    255) \
  MAP(a, b, c, d, Y_CPX3                   , Y_GAIN1        , \
            1,    0,    255,      0,    255) \
  MAP(a, b, c, d, Y_CPY0                   , Y_GAIN2        , \
            1,    0,      0,      0,    127) \
  MAP(a, b, c, d, Y_CPY1                   , Y_GAIN2        , \
            1,    0,     16,      0,    127) \
  MAP(a, b, c, d, Y_CPY2                   , Y_GAIN2        , \
            1,    0,     64,      0,    127) \
  MAP(a, b, c, d, Y_SP2                    , Y_GAIN2        , \
            1,    0,      0,      0,    127) \
  MAP(a, b, c, d, UV_X1                    , UV_GAIN1       , \
            1,    0,      5,      0,    255) \
  MAP(a, b, c, d, UV_X2                    , UV_GAIN1       , \
            1,    0,     37,      0,    255) \
  MAP(a, b, c, d, UV_X3                    , UV_GAIN1       , \
            1,    0,    255,      0,    255) \
  MAP(a, b, c, d, UV_GAIN1                 , UV_GAIN2       , \
            1,    0,     64,      0,     64) \
  MAP(a, b, c, d, UV_GAIN2                 , UV_GAIN2       , \
            1,    0,      0,      0,     64) \
  MAP(a, b, c, d, UV_GAIN_SP2              , UV_GAIN2       , \
            1,    0,      0,      0,   1023) \
  MAP(a, b, c, d, HUE_X1                   , HUE_GAIN1      , \
            1,    0,      0,      0,    359) \
  MAP(a, b, c, d, HUE_X2                   , HUE_GAIN1      , \
            1,    0,     16,      0,    359) \
  MAP(a, b, c, d, HUE_X3                   , HUE_GAIN1      , \
            1,    0,    270,      0,    359) \
  MAP(a, b, c, d, HUE_X4                   , HUE_GAIN2      , \
            1,    0,    286,      0,    359) \
  MAP(a, b, c, d, HUE_GAIN1                , HUE_GAIN2      , \
            1,    0,     64,      0,     64) \
  MAP(a, b, c, d, HUE_GAIN2                , HUE_GAIN2      , \
            1,    0,      0,      0,     64) \
  MAP(a, b, c, d, RSV1                     , RSV1           , \
            1,    0,      0,      0, 2147483647) \
  MAP(a, b, c, d, RSV2                     , RSV2           , \
            1,    0,      0,      0, 2147483647) \

/*MAP(a, b, c, d, RegName                  , GroupName      ,
      SwClass, Type, DefVal, MinVal, MaxVal)*/
#define REGTBL_MSYUV_MSCCR_F2(MAP, a, b, c, d) \

/*MAP(a, b, c, d, RegName                  , GroupName      ,
      SwClass, Type, DefVal, MinVal, MaxVal)*/
#define REGTBL_MSYUV_MSCCR_F3(MAP, a, b, c, d) \

/*MAP(a, b, c, d, RegName                  , GroupName      ,
      SwClass, Type, DefVal, MinVal, MaxVal)*/
#define REGTBL_MSYUV_MSCCR_F4(MAP, a, b, c, d) \

/*MAP(a, b, c, d, RegName                  , GroupName      ,
      SwClass, Type, DefVal, MinVal, MaxVal)*/
#define REGTBL_MSYUV_MSCCR_F5(MAP, a, b, c, d) \

#endif  // AAA_ISPHAL_SRC_V2_0_ISP_MGR_HELPER_MSYUV_MGR_FW_MSYUV_REGTBL_REGTBL_MSYUV_MSCCR_H_
