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

#ifndef AAA_ISPHAL_SRC_V2_0_ISP_MGR_HELPER_MSYUV_MGR_FW_MSYUV_REGTBL_REGTBL_ABF_H_
#define AAA_ISPHAL_SRC_V2_0_ISP_MGR_HELPER_MSYUV_MGR_FW_MSYUV_REGTBL_REGTBL_ABF_H_

/*MAP(a, b, c, d, RegName                  , GroupName      ,
      SwClass, Type, DefVal, MinVal, MaxVal)*/
#define REGTBL_ABF(MAP, a, b, c, d) \
  MAP(a, b, c, d, ABF_NSR_IDX              , CON1           , \
            1,    0,      1,      0,      5) \
  MAP(a, b, c, d, ABF_BIL_IDX              , CON1           , \
            1,    0,      2,      0,      4) \
  MAP(a, b, c, d, ABF_EN                   , CON1           , \
            1,    0,      0,      0,      1) \
  MAP(a, b, c, d, ABF_NSR_R1_GAIN          , CON2           , \
            1,    0,     15,      0,     15) \
  MAP(a, b, c, d, ABF_NSR_R2_GAIN          , CON2           , \
            1,    0,      8,      0,     15) \
  MAP(a, b, c, d, ABF_BF_U_OFST            , CON2           , \
            1,    0,     20,      0,     63) \
  MAP(a, b, c, d, ABF_R2                   , RCON           , \
            1,    0,   -190,   -256,    255) \
  MAP(a, b, c, d, ABF_R1                   , RCON           , \
            1,    0,    190,   -256,    255) \
  MAP(a, b, c, d, ABF_Y3                   , YLUT           , \
            1,    0,    186,      0,    255) \
  MAP(a, b, c, d, ABF_Y2                   , YLUT           , \
            1,    0,    150,      0,    255) \
  MAP(a, b, c, d, ABF_Y1                   , YLUT           , \
            1,    0,      1,      0,    255) \
  MAP(a, b, c, d, ABF_Y0                   , YLUT           , \
            1,    0,      0,      0,    255) \
  MAP(a, b, c, d, ABF_CX3                  , CXLUT          , \
            1,    0,    210,      0,    255) \
  MAP(a, b, c, d, ABF_CX2                  , CXLUT          , \
            1,    0,    198,      0,    255) \
  MAP(a, b, c, d, ABF_CX1                  , CXLUT          , \
            1,    0,    138,      0,    255) \
  MAP(a, b, c, d, ABF_CX0                  , CXLUT          , \
            1,    0,    126,      0,    255) \
  MAP(a, b, c, d, ABF_CY3                  , CYLUT          , \
            1,    0,    205,      0,    255) \
  MAP(a, b, c, d, ABF_CY2                  , CYLUT          , \
            1,    0,    184,      0,    255) \
  MAP(a, b, c, d, ABF_CY1                  , CYLUT          , \
            1,    0,    140,      0,    255) \
  MAP(a, b, c, d, ABF_CY0                  , CYLUT          , \
            1,    0,    132,      0,    255) \
  MAP(a, b, c, d, ABF_Y_SP1                , YSP            , \
            1,    0,    -14,   -512,    511) \
  MAP(a, b, c, d, ABF_Y_SP0                , YSP            , \
            1,    0,    511,   -512,    511) \
  MAP(a, b, c, d, ABF_CX_SP1               , CXSP           , \
            1,    0,    -36,   -512,    511) \
  MAP(a, b, c, d, ABF_CX_SP0               , CXSP           , \
            1,    0,     56,   -512,    511) \
  MAP(a, b, c, d, ABF_CY_SP1               , CYSP           , \
            1,    0,    -24,   -512,    511) \
  MAP(a, b, c, d, ABF_CY_SP0               , CYSP           , \
            1,    0,     64,   -512,    511) \
  MAP(a, b, c, d, ABF_STHRE_B              , CLP            , \
            1,    0,    250,      0,    255) \
  MAP(a, b, c, d, ABF_STHRE_G              , CLP            , \
            1,    0,    250,      0,    255) \
  MAP(a, b, c, d, ABF_STHRE_R              , CLP            , \
            1,    0,    250,      0,    255) \

#endif  // AAA_ISPHAL_SRC_V2_0_ISP_MGR_HELPER_MSYUV_MGR_FW_MSYUV_REGTBL_REGTBL_ABF_H_
