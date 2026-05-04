/* Copyright Statement:
 *
 * This software/firmware and related documentation ("MediaTek Software") are
 * protected under relevant copyright laws. The information contained herein
 * is confidential and proprietary to MediaTek Inc. and/or its licensors.
 * Without the prior written permission of MediaTek inc. and/or its licensors,
 * any reproduction, modification, use or disclosure of MediaTek Software,
 * and information contained herein, in whole or in part, shall be strictly
 * prohibited.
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
 * THIRD PARTY FOR ANY WARRANTY CLAIM RELATING THERETO. RECEIVER EXPRESSLY
 * ACKNOWLEDGES THAT IT IS RECEIVER'S SOLE RESPONSIBILITY TO OBTAIN FROM ANY
 * THIRD PARTY ALL PROPER LICENSES CONTAINED IN MEDIATEK SOFTWARE. MEDIATEK
 * SHALL ALSO NOT BE RESPONSIBLE FOR ANY MEDIATEK SOFTWARE RELEASES MADE TO
 * RECEIVER'S SPECIFICATION OR TO CONFORM TO A PARTICULAR STANDARD OR OPEN
 * FORUM. RECEIVER'S SOLE AND EXCLUSIVE REMEDY AND MEDIATEK'S ENTIRE AND
 * CUMULATIVE LIABILITY WITH RESPECT TO THE MEDIATEK SOFTWARE RELEASED HEREUNDER
 * WILL BE, AT MEDIATEK'S OPTION, TO REVISE OR REPLACE THE MEDIATEK SOFTWARE AT
 * ISSUE, OR REFUND ANY SOFTWARE LICENSE FEES OR SERVICE CHARGE PAID BY RECEIVER
 * TO MEDIATEK FOR SUCH MEDIATEK SOFTWARE AT ISSUE.
 *
 * The following software/firmware and/or related documentation ("MediaTek
 * Software") have been modified by MediaTek Inc. All revisions are subject to
 * any receiver's applicable license agreements with MediaTek Inc.
 */

#define LOG_TAG "ccm_interpolation"

#ifndef ENABLE_MY_LOG
#define ENABLE_MY_LOG (1)
#endif

#include <aaahal/source/Hal3A/utils/property_utils.h>
#include <isphalimp/utils/Properties.h>  // mtk::isphal::GET_PROP
#include <ccm_interpolation.h>
#include <math.h>
#include <mtkcam-interfaces/utils/std/Log.h>
#include <mtkcam-interfaces/utils/std/ULog.h>
#include <stdlib.h>
#include <string.h>
#include <utilSystrace.h>

#define INTER_LOGD(fmt, arg...) \
  CAM_ULOGD(NSCam::Utils::ULog::MOD_HALISP_QUALITY, fmt, ##arg)

#define COLOR_LOG_IF(cond, ...) \
  do {                          \
    if ((cond)) {               \
      INTER_LOGD(__VA_ARGS__);  \
    }                           \
  } while (0)

MBOOL bSmoothCCM_Debug = MFALSE;
MBOOL bSmoothCCM_Setting = MFALSE;
MBOOL bSmoothCCM_default = MFALSE;
MBOOL bSmoothCCM_coef = MFALSE;
MUINT32 g_Smooth_CCM_Ver = 221;  // V2.20
MBOOL coef[3];

MVOID CCM_ParamParser(MUINT32 idx,
                      const isp_fwccm_Param& rCCM,
                      ISP_CCM_2D_T& rCCM_Param,
                      MINT32 maxInt,
                      MINT32 compInt) {
  // CT0_M11
  COLOR_LOG_IF(bSmoothCCM_Debug, "maxInt = %d\n", maxInt);
  if (rCCM.CCM_CNV0_00 > maxInt) {
    COLOR_LOG_IF(bSmoothCCM_Debug, "rCCM.CCM_CNV0_00 = %d\n", rCCM.CCM_CNV0_00);
    rCCM_Param.M11[idx][0] = rCCM.CCM_CNV0_00 - compInt;
    COLOR_LOG_IF(bSmoothCCM_Debug, "rCCM_Param.M11[idx][0] = %d\n",
                 rCCM_Param.M11[idx][0]);
  } else {
    COLOR_LOG_IF(bSmoothCCM_Debug, "else_rCCM.CCM_CNV0_00 = %d\n",
                 rCCM.CCM_CNV0_00);
    rCCM_Param.M11[idx][0] = rCCM.CCM_CNV0_00;
    COLOR_LOG_IF(bSmoothCCM_Debug, "else_rCCM_Param.M11[idx][0] = %d\n",
                 rCCM_Param.M11[idx][0]);
  }
  // CT0_M12
  if (rCCM.CCM_CNV0_01 > maxInt) {
    COLOR_LOG_IF(bSmoothCCM_Debug, "rCCM.CCM_CNV0_01 = %d\n", rCCM.CCM_CNV0_01);
    rCCM_Param.M12[idx][0] = rCCM.CCM_CNV0_01 - compInt;
    COLOR_LOG_IF(bSmoothCCM_Debug, "rCCM_Param.M12[idx][0] = %d\n",
                 rCCM_Param.M12[idx][0]);
  } else {
    COLOR_LOG_IF(bSmoothCCM_Debug, "else_rCCM.CCM_CNV0_01 = %d\n",
                 rCCM.CCM_CNV0_01);
    rCCM_Param.M12[idx][0] = rCCM.CCM_CNV0_01;
    COLOR_LOG_IF(bSmoothCCM_Debug, "else_rCCM_Param.M12[idx][0] = %d\n",
                 rCCM_Param.M12[idx][0]);
  }
  // CT0_M13
  if (rCCM.CCM_CNV0_02 > maxInt) {
    COLOR_LOG_IF(bSmoothCCM_Debug, "rCCM.CCM_CNV0_02 = %d\n", rCCM.CCM_CNV0_02);
    rCCM_Param.M13[idx][0] = rCCM.CCM_CNV0_02 - compInt;
    COLOR_LOG_IF(bSmoothCCM_Debug, "rCCM_Param.M13[idx][0] = %d\n",
                 rCCM_Param.M13[idx][0]);
  } else {
    COLOR_LOG_IF(bSmoothCCM_Debug, "else_rCCM.CCM_CNV0_02 = %d\n",
                 rCCM.CCM_CNV0_02);
    rCCM_Param.M13[idx][0] = rCCM.CCM_CNV0_02;
    COLOR_LOG_IF(bSmoothCCM_Debug, "else_rCCM_Param.M13[idx][0] = %d\n",
                 rCCM_Param.M13[idx][0]);
  }
  // CT0_M21
  if (rCCM.CCM_CNV0_10 > maxInt) {
    COLOR_LOG_IF(bSmoothCCM_Debug, "rCCM.CCM_CNV0_10 = %d\n", rCCM.CCM_CNV0_10);
    rCCM_Param.M21[idx][0] = rCCM.CCM_CNV0_10 - compInt;
    COLOR_LOG_IF(bSmoothCCM_Debug, "rCCM_Param.M21[idx][0] = %d\n",
                 rCCM_Param.M21[idx][0]);
  } else {
    COLOR_LOG_IF(bSmoothCCM_Debug, "else_rCCM.CCM_CNV0_10 = %d\n",
                 rCCM.CCM_CNV0_10);
    rCCM_Param.M21[idx][0] = rCCM.CCM_CNV0_10;
    COLOR_LOG_IF(bSmoothCCM_Debug, "else_rCCM_Param.M21[idx][0] = %d\n",
                 rCCM_Param.M21[idx][0]);
  }
  // CT0_M22
  if (rCCM.CCM_CNV0_11 > maxInt) {
    COLOR_LOG_IF(bSmoothCCM_Debug, "rCCM.CCM_CNV0_11 = %d\n", rCCM.CCM_CNV0_11);
    rCCM_Param.M22[idx][0] = rCCM.CCM_CNV0_11 - compInt;
    COLOR_LOG_IF(bSmoothCCM_Debug, "rCCM_Param.M22[idx][0] = %d\n",
                 rCCM_Param.M22[idx][0]);
  } else {
    COLOR_LOG_IF(bSmoothCCM_Debug, "else_rCCM.CCM_CNV0_11 = %d\n",
                 rCCM.CCM_CNV0_11);
    rCCM_Param.M22[idx][0] = rCCM.CCM_CNV0_11;
    COLOR_LOG_IF(bSmoothCCM_Debug, "else_rCCM_Param.M22[idx][0] = %d\n",
                 rCCM_Param.M22[idx][0]);
  }
  // CT0_M23
  if (rCCM.CCM_CNV0_12 > maxInt) {
    COLOR_LOG_IF(bSmoothCCM_Debug, "rCCM.CCM_CNV0_12 = %d\n", rCCM.CCM_CNV0_12);
    rCCM_Param.M23[idx][0] = rCCM.CCM_CNV0_12 - compInt;
    COLOR_LOG_IF(bSmoothCCM_Debug, "rCCM_Param.M23[idx][0] = %d\n",
                 rCCM_Param.M23[idx][0]);
  } else {
    COLOR_LOG_IF(bSmoothCCM_Debug, "else_rCCM.CCM_CNV0_12 = %d\n",
                 rCCM.CCM_CNV0_12);
    rCCM_Param.M23[idx][0] = rCCM.CCM_CNV0_12;
    COLOR_LOG_IF(bSmoothCCM_Debug, "else_rCCM_Param.M23[idx][0] = %d\n",
                 rCCM_Param.M23[idx][0]);
  }
  // CT0_M31
  if (rCCM.CCM_CNV0_20 > maxInt) {
    COLOR_LOG_IF(bSmoothCCM_Debug, "rCCM.CCM_CNV0_20 = %d\n", rCCM.CCM_CNV0_20);
    rCCM_Param.M31[idx][0] = rCCM.CCM_CNV0_20 - compInt;
    COLOR_LOG_IF(bSmoothCCM_Debug, "rCCM_Param.M31[idx][0] = %d\n",
                 rCCM_Param.M31[idx][0]);
  } else {
    COLOR_LOG_IF(bSmoothCCM_Debug, "else_rCCM.CCM_CNV0_20 = %d\n",
                 rCCM.CCM_CNV0_20);
    rCCM_Param.M31[idx][0] = rCCM.CCM_CNV0_20;
    COLOR_LOG_IF(bSmoothCCM_Debug, "else_rCCM_Param.M31[idx][0] = %d\n",
                 rCCM_Param.M31[idx][0]);
  }
  // CT0_M32
  if (rCCM.CCM_CNV0_21 > maxInt) {
    COLOR_LOG_IF(bSmoothCCM_Debug, "rCCM.CCM_CNV0_21 = %d\n", rCCM.CCM_CNV0_21);
    rCCM_Param.M32[idx][0] = rCCM.CCM_CNV0_21 - compInt;
    COLOR_LOG_IF(bSmoothCCM_Debug, "rCCM_Param.M32[idx][0] = %d\n",
                 rCCM_Param.M32[idx][0]);
  } else {
    COLOR_LOG_IF(bSmoothCCM_Debug, "else_rCCM.CCM_CNV0_21 = %d\n",
                 rCCM.CCM_CNV0_21);
    rCCM_Param.M32[idx][0] = rCCM.CCM_CNV0_21;
    COLOR_LOG_IF(bSmoothCCM_Debug, "else_rCCM_Param.M32[idx][0] = %d\n",
                 rCCM_Param.M32[idx][0]);
  }
  // CT0_M33
  if (rCCM.CCM_CNV0_22 > maxInt) {
    COLOR_LOG_IF(bSmoothCCM_Debug, "rCCM.CCM_CNV0_22 = %d\n", rCCM.CCM_CNV0_22);
    rCCM_Param.M33[idx][0] = rCCM.CCM_CNV0_22 - compInt;
    COLOR_LOG_IF(bSmoothCCM_Debug, "rCCM_Param.M33[idx][0] = %d\n",
                 rCCM_Param.M33[idx][0]);
  } else {
    COLOR_LOG_IF(bSmoothCCM_Debug, "else_rCCM.CCM_CNV0_22 = %d\n",
                 rCCM.CCM_CNV0_22);
    rCCM_Param.M33[idx][0] = rCCM.CCM_CNV0_22;
    COLOR_LOG_IF(bSmoothCCM_Debug, "else_rCCM_Param.M33[idx][0] = %d\n",
                 rCCM_Param.M33[idx][0]);
  }
  // CT1_M11
  if (rCCM.CCM_CNV1_00 > maxInt)
    rCCM_Param.M11[idx][1] = rCCM.CCM_CNV1_00 - compInt;
  else
    rCCM_Param.M11[idx][1] = rCCM.CCM_CNV1_00;
  // CT1_M12
  if (rCCM.CCM_CNV1_01 > maxInt)
    rCCM_Param.M12[idx][1] = rCCM.CCM_CNV1_01 - compInt;
  else
    rCCM_Param.M12[idx][1] = rCCM.CCM_CNV1_01;
  // CT1_M13
  if (rCCM.CCM_CNV1_02 > maxInt)
    rCCM_Param.M13[idx][1] = rCCM.CCM_CNV1_02 - compInt;
  else
    rCCM_Param.M13[idx][1] = rCCM.CCM_CNV1_02;
  // CT1_M21
  if (rCCM.CCM_CNV1_10 > maxInt)
    rCCM_Param.M21[idx][1] = rCCM.CCM_CNV1_10 - compInt;
  else
    rCCM_Param.M21[idx][1] = rCCM.CCM_CNV1_10;
  // CT1_M22
  if (rCCM.CCM_CNV1_11 > maxInt)
    rCCM_Param.M22[idx][1] = rCCM.CCM_CNV1_11 - compInt;
  else
    rCCM_Param.M22[idx][1] = rCCM.CCM_CNV1_11;
  // CT1_M23
  if (rCCM.CCM_CNV1_12 > maxInt)
    rCCM_Param.M23[idx][1] = rCCM.CCM_CNV1_12 - compInt;
  else
    rCCM_Param.M23[idx][1] = rCCM.CCM_CNV1_12;
  // CT1_M31
  if (rCCM.CCM_CNV1_20 > maxInt)
    rCCM_Param.M31[idx][1] = rCCM.CCM_CNV1_20 - compInt;
  else
    rCCM_Param.M31[idx][1] = rCCM.CCM_CNV1_20;
  // CT1_M32
  if (rCCM.CCM_CNV1_21 > maxInt)
    rCCM_Param.M32[idx][1] = rCCM.CCM_CNV1_21 - compInt;
  else
    rCCM_Param.M32[idx][1] = rCCM.CCM_CNV1_21;
  // CT1_M33
  if (rCCM.CCM_CNV1_22 > maxInt)
    rCCM_Param.M33[idx][1] = rCCM.CCM_CNV1_22 - compInt;
  else
    rCCM_Param.M33[idx][1] = rCCM.CCM_CNV1_22;
  // CT2_M11
  if (rCCM.CCM_CNV2_00 > maxInt)
    rCCM_Param.M11[idx][2] = rCCM.CCM_CNV2_00 - compInt;
  else
    rCCM_Param.M11[idx][2] = rCCM.CCM_CNV2_00;
  // CT2_M12
  if (rCCM.CCM_CNV2_01 > maxInt)
    rCCM_Param.M12[idx][2] = rCCM.CCM_CNV2_01 - compInt;
  else
    rCCM_Param.M12[idx][2] = rCCM.CCM_CNV2_01;
  // CT2_M13
  if (rCCM.CCM_CNV2_02 > maxInt)
    rCCM_Param.M13[idx][2] = rCCM.CCM_CNV2_02 - compInt;
  else
    rCCM_Param.M13[idx][2] = rCCM.CCM_CNV2_02;
  // CT2_M21
  if (rCCM.CCM_CNV2_10 > maxInt)
    rCCM_Param.M21[idx][2] = rCCM.CCM_CNV2_10 - compInt;
  else
    rCCM_Param.M21[idx][2] = rCCM.CCM_CNV2_10;
  // CT2_M22
  if (rCCM.CCM_CNV2_11 > maxInt)
    rCCM_Param.M22[idx][2] = rCCM.CCM_CNV2_11 - compInt;
  else
    rCCM_Param.M22[idx][2] = rCCM.CCM_CNV2_11;
  // CT2_M23
  if (rCCM.CCM_CNV2_12 > maxInt)
    rCCM_Param.M23[idx][2] = rCCM.CCM_CNV2_12 - compInt;
  else
    rCCM_Param.M23[idx][2] = rCCM.CCM_CNV2_12;
  // CT2_M31
  if (rCCM.CCM_CNV2_20 > maxInt)
    rCCM_Param.M31[idx][2] = rCCM.CCM_CNV2_20 - compInt;
  else
    rCCM_Param.M31[idx][2] = rCCM.CCM_CNV2_20;
  // CT2_M32
  if (rCCM.CCM_CNV2_21 > maxInt)
    rCCM_Param.M32[idx][2] = rCCM.CCM_CNV2_21 - compInt;
  else
    rCCM_Param.M32[idx][2] = rCCM.CCM_CNV2_21;
  // CT2_M33
  if (rCCM.CCM_CNV2_22 > maxInt)
    rCCM_Param.M33[idx][2] = rCCM.CCM_CNV2_22 - compInt;
  else
    rCCM_Param.M33[idx][2] = rCCM.CCM_CNV2_22;
  // CT3_M11
  if (rCCM.CCM_CNV3_00 > maxInt)
    rCCM_Param.M11[idx][3] = rCCM.CCM_CNV3_00 - compInt;
  else
    rCCM_Param.M11[idx][3] = rCCM.CCM_CNV3_00;
  // CT3_M12
  if (rCCM.CCM_CNV3_01 > maxInt)
    rCCM_Param.M12[idx][3] = rCCM.CCM_CNV3_01 - compInt;
  else
    rCCM_Param.M12[idx][3] = rCCM.CCM_CNV3_01;
  // CT3_M13
  if (rCCM.CCM_CNV3_02 > maxInt)
    rCCM_Param.M13[idx][3] = rCCM.CCM_CNV3_02 - compInt;
  else
    rCCM_Param.M13[idx][3] = rCCM.CCM_CNV3_02;
  // CT3_M21
  if (rCCM.CCM_CNV3_10 > maxInt)
    rCCM_Param.M21[idx][3] = rCCM.CCM_CNV3_10 - compInt;
  else
    rCCM_Param.M21[idx][3] = rCCM.CCM_CNV3_10;
  // CT3_M22
  if (rCCM.CCM_CNV3_11 > maxInt)
    rCCM_Param.M22[idx][3] = rCCM.CCM_CNV3_11 - compInt;
  else
    rCCM_Param.M22[idx][3] = rCCM.CCM_CNV3_11;
  // CT3_M23
  if (rCCM.CCM_CNV3_12 > maxInt)
    rCCM_Param.M23[idx][3] = rCCM.CCM_CNV3_12 - compInt;
  else
    rCCM_Param.M23[idx][3] = rCCM.CCM_CNV3_12;
  // CT3_M31
  if (rCCM.CCM_CNV3_20 > maxInt)
    rCCM_Param.M31[idx][3] = rCCM.CCM_CNV3_20 - compInt;
  else
    rCCM_Param.M31[idx][3] = rCCM.CCM_CNV3_20;
  // CT3_M32
  if (rCCM.CCM_CNV3_21 > maxInt)
    rCCM_Param.M32[idx][3] = rCCM.CCM_CNV3_21 - compInt;
  else
    rCCM_Param.M32[idx][3] = rCCM.CCM_CNV3_21;
  // CT3_M33
  if (rCCM.CCM_CNV3_22 > maxInt)
    rCCM_Param.M33[idx][3] = rCCM.CCM_CNV3_22 - compInt;
  else
    rCCM_Param.M33[idx][3] = rCCM.CCM_CNV3_22;
  // CT4_M11
  if (rCCM.CCM_CNV4_00 > maxInt)
    rCCM_Param.M11[idx][4] = rCCM.CCM_CNV4_00 - compInt;
  else
    rCCM_Param.M11[idx][4] = rCCM.CCM_CNV4_00;
  // CT4_M12
  if (rCCM.CCM_CNV4_01 > maxInt)
    rCCM_Param.M12[idx][4] = rCCM.CCM_CNV4_01 - compInt;
  else
    rCCM_Param.M12[idx][4] = rCCM.CCM_CNV4_01;
  // CT4_M13
  if (rCCM.CCM_CNV4_02 > maxInt)
    rCCM_Param.M13[idx][4] = rCCM.CCM_CNV4_02 - compInt;
  else
    rCCM_Param.M13[idx][4] = rCCM.CCM_CNV4_02;
  // CT4_M21
  if (rCCM.CCM_CNV4_10 > maxInt)
    rCCM_Param.M21[idx][4] = rCCM.CCM_CNV4_10 - compInt;
  else
    rCCM_Param.M21[idx][4] = rCCM.CCM_CNV4_10;
  // CT4_M22
  if (rCCM.CCM_CNV4_11 > maxInt)
    rCCM_Param.M22[idx][4] = rCCM.CCM_CNV4_11 - compInt;
  else
    rCCM_Param.M22[idx][4] = rCCM.CCM_CNV4_11;
  // CT4_M23
  if (rCCM.CCM_CNV4_12 > maxInt)
    rCCM_Param.M23[idx][4] = rCCM.CCM_CNV4_12 - compInt;
  else
    rCCM_Param.M23[idx][4] = rCCM.CCM_CNV4_12;
  // CT4_M31
  if (rCCM.CCM_CNV4_20 > maxInt)
    rCCM_Param.M31[idx][4] = rCCM.CCM_CNV4_20 - compInt;
  else
    rCCM_Param.M31[idx][4] = rCCM.CCM_CNV4_20;
  // CT4_M32
  if (rCCM.CCM_CNV4_21 > maxInt)
    rCCM_Param.M32[idx][4] = rCCM.CCM_CNV4_21 - compInt;
  else
    rCCM_Param.M32[idx][4] = rCCM.CCM_CNV4_21;
  // CT4_M33
  if (rCCM.CCM_CNV4_22 > maxInt)
    rCCM_Param.M33[idx][4] = rCCM.CCM_CNV4_22 - compInt;
  else
    rCCM_Param.M33[idx][4] = rCCM.CCM_CNV4_22;
  // CT5_M11
  if (rCCM.CCM_CNV5_00 > maxInt)
    rCCM_Param.M11[idx][5] = rCCM.CCM_CNV5_00 - compInt;
  else
    rCCM_Param.M11[idx][5] = rCCM.CCM_CNV5_00;
  // CT5_M12
  if (rCCM.CCM_CNV5_01 > maxInt)
    rCCM_Param.M12[idx][5] = rCCM.CCM_CNV5_01 - compInt;
  else
    rCCM_Param.M12[idx][5] = rCCM.CCM_CNV5_01;
  // CT5_M13
  if (rCCM.CCM_CNV5_02 > maxInt)
    rCCM_Param.M13[idx][5] = rCCM.CCM_CNV5_02 - compInt;
  else
    rCCM_Param.M13[idx][5] = rCCM.CCM_CNV5_02;
  // CT5_M21
  if (rCCM.CCM_CNV5_10 > maxInt)
    rCCM_Param.M21[idx][5] = rCCM.CCM_CNV5_10 - compInt;
  else
    rCCM_Param.M21[idx][5] = rCCM.CCM_CNV5_10;
  // CT5_M22
  if (rCCM.CCM_CNV5_11 > maxInt)
    rCCM_Param.M22[idx][5] = rCCM.CCM_CNV5_11 - compInt;
  else
    rCCM_Param.M22[idx][5] = rCCM.CCM_CNV5_11;
  // CT5_M23
  if (rCCM.CCM_CNV5_12 > maxInt)
    rCCM_Param.M23[idx][5] = rCCM.CCM_CNV5_12 - compInt;
  else
    rCCM_Param.M23[idx][5] = rCCM.CCM_CNV5_12;
  // CT5_M31
  if (rCCM.CCM_CNV5_20 > maxInt)
    rCCM_Param.M31[idx][5] = rCCM.CCM_CNV5_20 - compInt;
  else
    rCCM_Param.M31[idx][5] = rCCM.CCM_CNV5_20;
  // CT5_M32
  if (rCCM.CCM_CNV5_21 > maxInt)
    rCCM_Param.M32[idx][5] = rCCM.CCM_CNV5_21 - compInt;
  else
    rCCM_Param.M32[idx][5] = rCCM.CCM_CNV5_21;
  // CT5_M33
  if (rCCM.CCM_CNV5_22 > maxInt)
    rCCM_Param.M33[idx][5] = rCCM.CCM_CNV5_22 - compInt;
  else
    rCCM_Param.M33[idx][5] = rCCM.CCM_CNV5_22;
  // CT6_M11
  if (rCCM.CCM_CNV6_00 > maxInt)
    rCCM_Param.M11[idx][6] = rCCM.CCM_CNV6_00 - compInt;
  else
    rCCM_Param.M11[idx][6] = rCCM.CCM_CNV6_00;
  // CT6_M12
  if (rCCM.CCM_CNV6_01 > maxInt)
    rCCM_Param.M12[idx][6] = rCCM.CCM_CNV6_01 - compInt;
  else
    rCCM_Param.M12[idx][6] = rCCM.CCM_CNV6_01;
  // CT6_M13
  if (rCCM.CCM_CNV6_02 > maxInt)
    rCCM_Param.M13[idx][6] = rCCM.CCM_CNV6_02 - compInt;
  else
    rCCM_Param.M13[idx][6] = rCCM.CCM_CNV6_02;
  // CT6_M21
  if (rCCM.CCM_CNV6_10 > maxInt)
    rCCM_Param.M21[idx][6] = rCCM.CCM_CNV6_10 - compInt;
  else
    rCCM_Param.M21[idx][6] = rCCM.CCM_CNV6_10;
  // CT6_M22
  if (rCCM.CCM_CNV6_11 > maxInt)
    rCCM_Param.M22[idx][6] = rCCM.CCM_CNV6_11 - compInt;
  else
    rCCM_Param.M22[idx][6] = rCCM.CCM_CNV6_11;
  // CT6_M23
  if (rCCM.CCM_CNV6_12 > maxInt)
    rCCM_Param.M23[idx][6] = rCCM.CCM_CNV6_12 - compInt;
  else
    rCCM_Param.M23[idx][6] = rCCM.CCM_CNV6_12;
  // CT6_M31
  if (rCCM.CCM_CNV6_20 > maxInt)
    rCCM_Param.M31[idx][6] = rCCM.CCM_CNV6_20 - compInt;
  else
    rCCM_Param.M31[idx][6] = rCCM.CCM_CNV6_20;
  // CT6_M32
  if (rCCM.CCM_CNV6_21 > maxInt)
    rCCM_Param.M32[idx][6] = rCCM.CCM_CNV6_21 - compInt;
  else
    rCCM_Param.M32[idx][6] = rCCM.CCM_CNV6_21;
  // CT6_M33
  if (rCCM.CCM_CNV6_22 > maxInt)
    rCCM_Param.M33[idx][6] = rCCM.CCM_CNV6_22 - compInt;
  else
    rCCM_Param.M33[idx][6] = rCCM.CCM_CNV6_22;
  // CT7_M11
  if (rCCM.CCM_CNV7_00 > maxInt)
    rCCM_Param.M11[idx][7] = rCCM.CCM_CNV7_00 - compInt;
  else
    rCCM_Param.M11[idx][7] = rCCM.CCM_CNV7_00;
  // CT7_M12
  if (rCCM.CCM_CNV7_01 > maxInt)
    rCCM_Param.M12[idx][7] = rCCM.CCM_CNV7_01 - compInt;
  else
    rCCM_Param.M12[idx][7] = rCCM.CCM_CNV7_01;
  // CT7_M13
  if (rCCM.CCM_CNV7_02 > maxInt)
    rCCM_Param.M13[idx][7] = rCCM.CCM_CNV7_02 - compInt;
  else
    rCCM_Param.M13[idx][7] = rCCM.CCM_CNV7_02;
  // CT7_M21
  if (rCCM.CCM_CNV7_10 > maxInt)
    rCCM_Param.M21[idx][7] = rCCM.CCM_CNV7_10 - compInt;
  else
    rCCM_Param.M21[idx][7] = rCCM.CCM_CNV7_10;
  // CT7_M22
  if (rCCM.CCM_CNV7_11 > maxInt)
    rCCM_Param.M22[idx][7] = rCCM.CCM_CNV7_11 - compInt;
  else
    rCCM_Param.M22[idx][7] = rCCM.CCM_CNV7_11;
  // CT7_M23
  if (rCCM.CCM_CNV7_12 > maxInt)
    rCCM_Param.M23[idx][7] = rCCM.CCM_CNV7_12 - compInt;
  else
    rCCM_Param.M23[idx][7] = rCCM.CCM_CNV7_12;
  // CT7_M31
  if (rCCM.CCM_CNV7_20 > maxInt)
    rCCM_Param.M31[idx][7] = rCCM.CCM_CNV7_20 - compInt;
  else
    rCCM_Param.M31[idx][7] = rCCM.CCM_CNV7_20;
  // CT7_M32
  if (rCCM.CCM_CNV7_21 > maxInt)
    rCCM_Param.M32[idx][7] = rCCM.CCM_CNV7_21 - compInt;
  else
    rCCM_Param.M32[idx][7] = rCCM.CCM_CNV7_21;
  // CT7_M33
  if (rCCM.CCM_CNV7_22 > maxInt)
    rCCM_Param.M33[idx][7] = rCCM.CCM_CNV7_22 - compInt;
  else
    rCCM_Param.M33[idx][7] = rCCM.CCM_CNV7_22;
  // CT8_M11
  if (rCCM.CCM_CNV8_00 > maxInt)
    rCCM_Param.M11[idx][8] = rCCM.CCM_CNV8_00 - compInt;
  else
    rCCM_Param.M11[idx][8] = rCCM.CCM_CNV8_00;
  // CT8_M12
  if (rCCM.CCM_CNV8_01 > maxInt)
    rCCM_Param.M12[idx][8] = rCCM.CCM_CNV8_01 - compInt;
  else
    rCCM_Param.M12[idx][8] = rCCM.CCM_CNV8_01;
  // CT8_M13
  if (rCCM.CCM_CNV8_02 > maxInt)
    rCCM_Param.M13[idx][8] = rCCM.CCM_CNV8_02 - compInt;
  else
    rCCM_Param.M13[idx][8] = rCCM.CCM_CNV8_02;
  // CT8_M21
  if (rCCM.CCM_CNV8_10 > maxInt)
    rCCM_Param.M21[idx][8] = rCCM.CCM_CNV8_10 - compInt;
  else
    rCCM_Param.M21[idx][8] = rCCM.CCM_CNV8_10;
  // CT8_M22
  if (rCCM.CCM_CNV8_11 > maxInt)
    rCCM_Param.M22[idx][8] = rCCM.CCM_CNV8_11 - compInt;
  else
    rCCM_Param.M22[idx][8] = rCCM.CCM_CNV8_11;
  // CT8_M23
  if (rCCM.CCM_CNV8_12 > maxInt)
    rCCM_Param.M23[idx][8] = rCCM.CCM_CNV8_12 - compInt;
  else
    rCCM_Param.M23[idx][8] = rCCM.CCM_CNV8_12;
  // CT8_M31
  if (rCCM.CCM_CNV8_20 > maxInt)
    rCCM_Param.M31[idx][8] = rCCM.CCM_CNV8_20 - compInt;
  else
    rCCM_Param.M31[idx][8] = rCCM.CCM_CNV8_20;
  // CT8_M32
  if (rCCM.CCM_CNV8_21 > maxInt)
    rCCM_Param.M32[idx][8] = rCCM.CCM_CNV8_21 - compInt;
  else
    rCCM_Param.M32[idx][8] = rCCM.CCM_CNV8_21;
  // CT8_M33
  if (rCCM.CCM_CNV8_22 > maxInt)
    rCCM_Param.M33[idx][8] = rCCM.CCM_CNV8_22 - compInt;
  else
    rCCM_Param.M33[idx][8] = rCCM.CCM_CNV8_22;
  // CT9_M11
  if (rCCM.CCM_CNV9_00 > maxInt)
    rCCM_Param.M11[idx][9] = rCCM.CCM_CNV9_00 - compInt;
  else
    rCCM_Param.M11[idx][9] = rCCM.CCM_CNV9_00;
  // CT9_M12
  if (rCCM.CCM_CNV9_01 > maxInt)
    rCCM_Param.M12[idx][9] = rCCM.CCM_CNV9_01 - compInt;
  else
    rCCM_Param.M12[idx][9] = rCCM.CCM_CNV9_01;
  // CT9_M13
  if (rCCM.CCM_CNV9_02 > maxInt)
    rCCM_Param.M13[idx][9] = rCCM.CCM_CNV9_02 - compInt;
  else
    rCCM_Param.M13[idx][9] = rCCM.CCM_CNV9_02;
  // CT9_M21
  if (rCCM.CCM_CNV9_10 > maxInt)
    rCCM_Param.M21[idx][9] = rCCM.CCM_CNV9_10 - compInt;
  else
    rCCM_Param.M21[idx][9] = rCCM.CCM_CNV9_10;
  // CT9_M22
  if (rCCM.CCM_CNV9_11 > maxInt)
    rCCM_Param.M22[idx][9] = rCCM.CCM_CNV9_11 - compInt;
  else
    rCCM_Param.M22[idx][9] = rCCM.CCM_CNV9_11;
  // CT9_M23
  if (rCCM.CCM_CNV9_12 > maxInt)
    rCCM_Param.M23[idx][9] = rCCM.CCM_CNV9_12 - compInt;
  else
    rCCM_Param.M23[idx][9] = rCCM.CCM_CNV9_12;
  // CT9_M31
  if (rCCM.CCM_CNV9_20 > maxInt)
    rCCM_Param.M31[idx][9] = rCCM.CCM_CNV9_20 - compInt;
  else
    rCCM_Param.M31[idx][9] = rCCM.CCM_CNV9_20;
  // CT9_M32
  if (rCCM.CCM_CNV9_21 > maxInt)
    rCCM_Param.M32[idx][9] = rCCM.CCM_CNV9_21 - compInt;
  else
    rCCM_Param.M32[idx][9] = rCCM.CCM_CNV9_21;
  // CT9_M33
  if (rCCM.CCM_CNV9_22 > maxInt)
    rCCM_Param.M33[idx][9] = rCCM.CCM_CNV9_22 - compInt;
  else
    rCCM_Param.M33[idx][9] = rCCM.CCM_CNV9_22;
}

MVOID AWB_ParamParser(const isp_fwccm_Param& rCCMUpper,
                      const isp_fwccm_Param& rCCMLower,
                      AWB_GAIN_t* AWBGainUpper,
                      AWB_GAIN_t* AWBGainLower) {
  // UpperLV AWBgain
  AWBGainUpper[0].i4R = rCCMUpper.CCM_AWB0_R;
  AWBGainUpper[0].i4G = rCCMUpper.CCM_AWB0_G;
  AWBGainUpper[0].i4B = rCCMUpper.CCM_AWB0_B;
  AWBGainUpper[1].i4R = rCCMUpper.CCM_AWB1_R;
  AWBGainUpper[1].i4G = rCCMUpper.CCM_AWB1_G;
  AWBGainUpper[1].i4B = rCCMUpper.CCM_AWB1_B;
  AWBGainUpper[2].i4R = rCCMUpper.CCM_AWB2_R;
  AWBGainUpper[2].i4G = rCCMUpper.CCM_AWB2_G;
  AWBGainUpper[2].i4B = rCCMUpper.CCM_AWB2_B;
  AWBGainUpper[3].i4R = rCCMUpper.CCM_AWB3_R;
  AWBGainUpper[3].i4G = rCCMUpper.CCM_AWB3_G;
  AWBGainUpper[3].i4B = rCCMUpper.CCM_AWB3_B;
  AWBGainUpper[4].i4R = rCCMUpper.CCM_AWB4_R;
  AWBGainUpper[4].i4G = rCCMUpper.CCM_AWB4_G;
  AWBGainUpper[4].i4B = rCCMUpper.CCM_AWB4_B;
  AWBGainUpper[5].i4R = rCCMUpper.CCM_AWB5_R;
  AWBGainUpper[5].i4G = rCCMUpper.CCM_AWB5_G;
  AWBGainUpper[5].i4B = rCCMUpper.CCM_AWB5_B;
  AWBGainUpper[6].i4R = rCCMUpper.CCM_AWB6_R;
  AWBGainUpper[6].i4G = rCCMUpper.CCM_AWB6_G;
  AWBGainUpper[6].i4B = rCCMUpper.CCM_AWB6_B;
  AWBGainUpper[7].i4R = rCCMUpper.CCM_AWB7_R;
  AWBGainUpper[7].i4G = rCCMUpper.CCM_AWB7_G;
  AWBGainUpper[7].i4B = rCCMUpper.CCM_AWB7_B;
  AWBGainUpper[8].i4R = rCCMUpper.CCM_AWB8_R;
  AWBGainUpper[8].i4G = rCCMUpper.CCM_AWB8_G;
  AWBGainUpper[8].i4B = rCCMUpper.CCM_AWB8_B;
  AWBGainUpper[9].i4R = rCCMUpper.CCM_AWB9_R;
  AWBGainUpper[9].i4G = rCCMUpper.CCM_AWB9_G;
  AWBGainUpper[9].i4B = rCCMUpper.CCM_AWB9_B;
  // LowerLV AWBgain
  AWBGainLower[0].i4R = rCCMLower.CCM_AWB0_R;
  AWBGainLower[0].i4G = rCCMLower.CCM_AWB0_G;
  AWBGainLower[0].i4B = rCCMLower.CCM_AWB0_B;
  AWBGainLower[1].i4R = rCCMLower.CCM_AWB1_R;
  AWBGainLower[1].i4G = rCCMLower.CCM_AWB1_G;
  AWBGainLower[1].i4B = rCCMLower.CCM_AWB1_B;
  AWBGainLower[2].i4R = rCCMLower.CCM_AWB2_R;
  AWBGainLower[2].i4G = rCCMLower.CCM_AWB2_G;
  AWBGainLower[2].i4B = rCCMLower.CCM_AWB2_B;
  AWBGainLower[3].i4R = rCCMLower.CCM_AWB3_R;
  AWBGainLower[3].i4G = rCCMLower.CCM_AWB3_G;
  AWBGainLower[3].i4B = rCCMLower.CCM_AWB3_B;
  AWBGainLower[4].i4R = rCCMLower.CCM_AWB4_R;
  AWBGainLower[4].i4G = rCCMLower.CCM_AWB4_G;
  AWBGainLower[4].i4B = rCCMLower.CCM_AWB4_B;
  AWBGainLower[5].i4R = rCCMLower.CCM_AWB5_R;
  AWBGainLower[5].i4G = rCCMLower.CCM_AWB5_G;
  AWBGainLower[5].i4B = rCCMLower.CCM_AWB5_B;
  AWBGainLower[6].i4R = rCCMLower.CCM_AWB6_R;
  AWBGainLower[6].i4G = rCCMLower.CCM_AWB6_G;
  AWBGainLower[6].i4B = rCCMLower.CCM_AWB6_B;
  AWBGainLower[7].i4R = rCCMLower.CCM_AWB7_R;
  AWBGainLower[7].i4G = rCCMLower.CCM_AWB7_G;
  AWBGainLower[7].i4B = rCCMLower.CCM_AWB7_B;
  AWBGainLower[8].i4R = rCCMLower.CCM_AWB8_R;
  AWBGainLower[8].i4G = rCCMLower.CCM_AWB8_G;
  AWBGainLower[8].i4B = rCCMLower.CCM_AWB8_B;
  AWBGainLower[9].i4R = rCCMLower.CCM_AWB9_R;
  AWBGainLower[9].i4G = rCCMLower.CCM_AWB9_G;
  AWBGainLower[9].i4B = rCCMLower.CCM_AWB9_B;
}

MVOID BlendCCM(float* ratio,
               ISP_CCM_2D_T& rCCM_Param,
               ISP_CCM_T& rCCM_final,
               MUINT32 CT_pos,
               MUINT32 Idx,
               MUINT32 i4NumCT) {
  MINT32 ccm_float_int = 512;

  if (CT_pos > 100) {
    rCCM_final.M12 = rCCM_Param.M12[Idx][0];
    rCCM_final.M13 = rCCM_Param.M13[Idx][0];
    rCCM_final.M21 = rCCM_Param.M21[Idx][0];
    rCCM_final.M23 = rCCM_Param.M23[Idx][0];
    rCCM_final.M31 = rCCM_Param.M31[Idx][0];
    rCCM_final.M32 = rCCM_Param.M32[Idx][0];
    rCCM_final.M11 = ccm_float_int - rCCM_final.M12 - rCCM_final.M13;
    rCCM_final.M22 = ccm_float_int - rCCM_final.M21 - rCCM_final.M23;
    rCCM_final.M33 = ccm_float_int - rCCM_final.M31 - rCCM_final.M32;

    COLOR_LOG_IF(bSmoothCCM_Debug, "CCM[%d] result from lowest CT \n", Idx);
  } else if (CT_pos > i4NumCT) {
    rCCM_final.M12 = rCCM_Param.M12[Idx][i4NumCT - 1];
    rCCM_final.M13 = rCCM_Param.M13[Idx][i4NumCT - 1];
    rCCM_final.M21 = rCCM_Param.M21[Idx][i4NumCT - 1];
    rCCM_final.M23 = rCCM_Param.M23[Idx][i4NumCT - 1];
    rCCM_final.M31 = rCCM_Param.M31[Idx][i4NumCT - 1];
    rCCM_final.M32 = rCCM_Param.M32[Idx][i4NumCT - 1];
    rCCM_final.M11 = ccm_float_int - rCCM_final.M12 - rCCM_final.M13;
    rCCM_final.M22 = ccm_float_int - rCCM_final.M21 - rCCM_final.M23;
    rCCM_final.M33 = ccm_float_int - rCCM_final.M31 - rCCM_final.M32;

    COLOR_LOG_IF(bSmoothCCM_Debug, "CCM[%d] result from highest CT \n", Idx);
  } else {
    // 1st blending
    rCCM_final.M12 = (MINT32)(
        static_cast<float>(rCCM_Param.M12[Idx][CT_pos - 1] * (1 - ratio[0])) +
        static_cast<float>(rCCM_Param.M12[Idx][CT_pos + 1] * ratio[0]));
    rCCM_final.M13 = (MINT32)(
        static_cast<float>(rCCM_Param.M13[Idx][CT_pos - 1] * (1 - ratio[0])) +
        static_cast<float>(rCCM_Param.M13[Idx][CT_pos + 1] * ratio[0]));
    rCCM_final.M21 = (MINT32)(
        static_cast<float>(rCCM_Param.M21[Idx][CT_pos - 1] * (1 - ratio[0])) +
        static_cast<float>(rCCM_Param.M21[Idx][CT_pos + 1] * ratio[0]));
    rCCM_final.M23 = (MINT32)(
        static_cast<float>(rCCM_Param.M23[Idx][CT_pos - 1] * (1 - ratio[0])) +
        static_cast<float>(rCCM_Param.M23[Idx][CT_pos + 1] * ratio[0]));
    rCCM_final.M31 = (MINT32)(
        static_cast<float>(rCCM_Param.M31[Idx][CT_pos - 1] * (1 - ratio[0])) +
        static_cast<float>(rCCM_Param.M31[Idx][CT_pos + 1] * ratio[0]));
    rCCM_final.M32 = (MINT32)(
        static_cast<float>(rCCM_Param.M32[Idx][CT_pos - 1] * (1 - ratio[0])) +
        static_cast<float>(rCCM_Param.M32[Idx][CT_pos + 1] * ratio[0]));
    rCCM_final.M11 = ccm_float_int - rCCM_final.M12 - rCCM_final.M13;
    rCCM_final.M22 = ccm_float_int - rCCM_final.M21 - rCCM_final.M23;
    rCCM_final.M33 = ccm_float_int - rCCM_final.M31 - rCCM_final.M32;
    // 2nd blending
    rCCM_final.M12 = (MINT32)(
        static_cast<float>(rCCM_Param.M12[Idx][CT_pos] * (1 - ratio[1])) +
        static_cast<float>(rCCM_final.M12 * ratio[1]));
    rCCM_final.M13 = (MINT32)(
        static_cast<float>(rCCM_Param.M13[Idx][CT_pos] * (1 - ratio[1])) +
        static_cast<float>(rCCM_final.M13 * ratio[1]));
    rCCM_final.M21 = (MINT32)(
        static_cast<float>(rCCM_Param.M21[Idx][CT_pos] * (1 - ratio[1])) +
        static_cast<float>(rCCM_final.M21 * ratio[1]));
    rCCM_final.M23 = (MINT32)(
        static_cast<float>(rCCM_Param.M23[Idx][CT_pos] * (1 - ratio[1])) +
        static_cast<float>(rCCM_final.M23 * ratio[1]));
    rCCM_final.M31 = (MINT32)(
        static_cast<float>(rCCM_Param.M31[Idx][CT_pos] * (1 - ratio[1])) +
        static_cast<float>(rCCM_final.M31 * ratio[1]));
    rCCM_final.M32 = (MINT32)(
        static_cast<float>(rCCM_Param.M32[Idx][CT_pos] * (1 - ratio[1])) +
        static_cast<float>(rCCM_final.M32 * ratio[1]));
    rCCM_final.M11 = ccm_float_int - rCCM_final.M12 - rCCM_final.M13;
    rCCM_final.M22 = ccm_float_int - rCCM_final.M21 - rCCM_final.M23;
    rCCM_final.M33 = ccm_float_int - rCCM_final.M31 - rCCM_final.M32;
  }
}

MVOID Interpolation(AWB_GAIN_t& rCurrent,
                    MINT32 M,
                    MINT32 N,
                    MINT32 Idx,
                    ISP_CCM_2D_T& rCCM_Param,
                    ISP_CCM_T& rCCM_Output,
                    float* ratio,
                    MUINT32 Ctpos,
                    MUINT32 i4NumCT) {
  // R/B gain average and standard deviation
  MINT32 margin = 2;
  MINT32 max_ccm_int = (1 << (M + N)) - 1 - margin;
  MINT32 ccm_float_int = (1 << N);  // CCM_ACC = 1.M.N

  BlendCCM(ratio, rCCM_Param, rCCM_Output, Ctpos, Idx, i4NumCT);

  // Correct the diagonal term to make the sum of each row equal to
  // ccm_float_int
  rCCM_Output.M11 +=
      ccm_float_int - (rCCM_Output.M11 + rCCM_Output.M12 + rCCM_Output.M13);
  rCCM_Output.M22 +=
      ccm_float_int - (rCCM_Output.M21 + rCCM_Output.M22 + rCCM_Output.M23);
  rCCM_Output.M33 +=
      ccm_float_int - (rCCM_Output.M31 + rCCM_Output.M32 + rCCM_Output.M33);

  COLOR_LOG_IF(bSmoothCCM_Debug,
               "CCM interpolation results for set %d (0:upper, 1:lower)  = "
               "(%d, %d, %d, %d, %d, %d, %d, %d, %d)\n",
               Idx, rCCM_Output.M11, rCCM_Output.M12, rCCM_Output.M13,
               rCCM_Output.M21, rCCM_Output.M22, rCCM_Output.M23,
               rCCM_Output.M31, rCCM_Output.M32, rCCM_Output.M33);
}

MVOID GainProjection(AWB_GAIN_t const& rCurrent,
                     AWB_GAIN_t* AWBGain,
                     AWB_GAIN_t& rProj,
                     float* ratio,
                     MUINT32 NumCT,
                     MUINT32* CtPos) {
  MINT32 dl_vec_r, dl_vec_b;
  MINT32 curr_vec_r, curr_vec_b;
  MINT32 current_inner_prod;
  MINT32 dl_len_sq;
  MINT32 current_proj_R, current_proj_B, current_proj_G;
  MINT32 flag = 0;
  MINT32 CT_pos = 0;
  MINT32 CT_Interval = 0;
  MINT32 CT_center = 0;
  float* Center = new float[NumCT];
  float minDistance = 100.0;
  float* range = new float[4];

  for (int i = 0; i < 4; i++) {
    range[i] = 0.0;
  }

  for (int i = 0; i < 2; i++) {
    ratio[i] = 0.0;
  }

  if (rCurrent.i4R == AWBGain[0].i4R || rCurrent.i4R < AWBGain[0].i4R) {
    CT_pos = -1;
  } else if (rCurrent.i4R == AWBGain[NumCT - 1].i4R ||
             rCurrent.i4R > AWBGain[NumCT - 1].i4R) {
    CT_pos = NumCT + 10;
  } else {
    for (int j = 0; j < NumCT; j++) {
      if (rCurrent.i4R > AWBGain[j].i4R) {
        CT_Interval += 1;
        if (CT_Interval == NumCT) {
          CT_Interval = NumCT - 1;
        }
      }
    }
    for (int i = 0; i < NumCT; i++) {
      Center[i] = static_cast<float>(
          pow(((static_cast<float>(rCurrent.i4R) -
                static_cast<float>(AWBGain[i].i4R)) *
               0.01) * ((static_cast<float>(rCurrent.i4R) -
                         static_cast<float>(AWBGain[i].i4R)) *
                        0.01) +
                  ((static_cast<float>(rCurrent.i4B) -
                    static_cast<float>(AWBGain[i].i4B)) *
                   0.01) *
                      ((static_cast<float>(rCurrent.i4B) -
                        static_cast<float>(AWBGain[i].i4B)) *
                       0.01),
              0.5));
      if (Center[i] < minDistance) {
        minDistance = Center[i];
        minDistance = minDistance - 0.15;
        if (minDistance < 0) {
          minDistance = 0;
        }
        CT_center = i;
      }
    }
    if (CT_Interval - 1 > CT_center) {
      CT_pos = CT_center + 1;
    } else if (CT_Interval + 1 < CT_center) {
      CT_pos = CT_center - 1;
    } else {
      CT_pos = CT_center;
    }

    if (CT_pos == NumCT - 1) {
      CT_pos -= 1;
    } else if (CT_pos == 0) {
      CT_pos = 1;
    }
  }

  dl_vec_r = AWBGain[NumCT - 1].i4R - AWBGain[0].i4R;
  dl_vec_b = AWBGain[NumCT - 1].i4B - AWBGain[0].i4B;
  curr_vec_r = rCurrent.i4R - AWBGain[0].i4R;
  curr_vec_b = rCurrent.i4B - AWBGain[0].i4B;
  current_inner_prod = dl_vec_r * curr_vec_r + dl_vec_b * curr_vec_b;
  dl_len_sq = dl_vec_r * dl_vec_r + dl_vec_b * dl_vec_b;

  current_proj_R =
      (MINT32)(static_cast<float>(current_inner_prod) /
               static_cast<float>(dl_len_sq) * static_cast<float>(dl_vec_r));
  current_proj_R += AWBGain[0].i4R;
  current_proj_B =
      (MINT32)(static_cast<float>(current_inner_prod) /
               static_cast<float>(dl_len_sq) * static_cast<float>(dl_vec_b));
  current_proj_B += AWBGain[0].i4B;
  current_proj_G = 512;

  rProj.i4R = current_proj_R;
  rProj.i4B = current_proj_B;

  if (CT_pos > 0 && CT_pos < NumCT) {
    range[0] = static_cast<float>(
        pow(((static_cast<float>(current_proj_R) -
              static_cast<float>(AWBGain[CT_pos - 1].i4R)) *
             0.01) * ((static_cast<float>(current_proj_R) -
                       static_cast<float>(AWBGain[CT_pos - 1].i4R)) *
                      0.01) +
                ((static_cast<float>(current_proj_B) -
                  static_cast<float>(AWBGain[CT_pos - 1].i4B)) *
                 0.01) *
                    ((static_cast<float>(current_proj_B) -
                      static_cast<float>(AWBGain[CT_pos - 1].i4B)) *
                     0.01),
            0.5));
    range[1] = static_cast<float>(
        pow(((static_cast<float>(rCurrent.i4R) -
              static_cast<float>(AWBGain[CT_pos].i4R)) *
             0.01) * ((static_cast<float>(rCurrent.i4R) -
                       static_cast<float>(AWBGain[CT_pos].i4R)) *
                      0.01) +
                ((static_cast<float>(rCurrent.i4B) -
                  static_cast<float>(AWBGain[CT_pos].i4B)) *
                 0.01) *
                    ((static_cast<float>(rCurrent.i4B) -
                      static_cast<float>(AWBGain[CT_pos].i4B)) *
                     0.01),
            0.5));
    range[2] = static_cast<float>(
        pow(((static_cast<float>(current_proj_R) -
              static_cast<float>(AWBGain[CT_pos + 1].i4R)) *
             0.01) * ((static_cast<float>(current_proj_R) -
                       static_cast<float>(AWBGain[CT_pos + 1].i4R)) *
                      0.01) +
                ((static_cast<float>(current_proj_B) -
                  static_cast<float>(AWBGain[CT_pos + 1].i4B)) *
                 0.01) *
                    ((static_cast<float>(current_proj_B) -
                      static_cast<float>(AWBGain[CT_pos + 1].i4B)) *
                     0.01),
            0.5));
    range[3] =
        static_cast<float>(pow(((static_cast<float>(rCurrent.i4R) -
                                 static_cast<float>(current_proj_R)) *
                                0.01) * ((static_cast<float>(rCurrent.i4R) -
                                          static_cast<float>(current_proj_R)) *
                                         0.01) +
                                   ((static_cast<float>(rCurrent.i4B) -
                                     static_cast<float>(current_proj_B)) *
                                    0.01) *
                                       ((static_cast<float>(rCurrent.i4B) -
                                         static_cast<float>(current_proj_B)) *
                                        0.01),
                               0.5));
    ratio[0] =
        static_cast<float>(range[0]) /
        (static_cast<float>(range[0]) + static_cast<float>(range[2]) + 0.01);
    ratio[1] =
        static_cast<float>(range[1]) /
        (static_cast<float>(range[1]) + static_cast<float>(range[3]) + 0.01);

    COLOR_LOG_IF(bSmoothCCM_Debug,
                 "Initial Blending Ratio between CT%d/CT%d = (%f)\n",
                 (CT_pos - 1), (CT_pos + 1), (1 - ratio[0]));
    COLOR_LOG_IF(bSmoothCCM_Debug,
                 "Advanced Blending Ratio with estimated CT%d = (%f)\n", CT_pos,
                 (1 - ratio[1]));
  } else {
    range[0] = 1.0;
    range[1] = 1.0;
    range[2] = 1.0;
    range[3] = 1.0;
    ratio[0] = 1.0;
    ratio[1] = 1.0;
    COLOR_LOG_IF(bSmoothCCM_Debug, "CT out of range and clipped");
  }

  for (int i = 0; i < 2; i++) {
    if (ratio[i] < 0) {
      ratio[i] = 0;
    }
    if (ratio[i] > 1) {
      ratio[i] = 1;
    }
  }
  // debug info

  if (CT_pos < 0) {
    CT_pos += 200;
  }

  *CtPos = CT_pos;
  delete[] Center;
  delete[] range;
}

MVOID ISP_INTERPOLATION_CCM(ISP_CCM_T& rCCMOutput,
                            MINT16 UpperLV,
                            MINT16 LowerLV,
                            MINT16 HQC_Flag,
                            CCM_Info const& rColorInfo,
                            const isp_fwccm_Param& rCCMUpper,
                            const isp_fwccm_Param& rCCMLower,
                            ISP_CCM_T* pSmoothCCM_Record,
                            CCM_EXIF_INFO* pExif_info) {
  ISP_CCM_T rCCM_Output_Upper = {0};
  ISP_CCM_T rCCM_Output_Lower = {0};
  ISP_CCM_T rCCM_Output_Final = {0};
  ISP_CCM_T temp_CCM[2];
  ISP_CCM_2D_T rCCM_Param;

  // MUINT8 HQC_Flag = 1;
  MINT32 maxInt, compInt, ccm_float_int;
  AWB_GAIN_t rProj, vCurrent;
  AWB_GAIN_t AWBGainUpper[10];
  AWB_GAIN_t AWBGainLower[10];
  MUINT32 CtPos;
  MINT32 u4RealLV = rColorInfo.RealLV;
  MUINT32 i4NumCT_Upper = rCCMUpper.CCM_CT_VALID_NUM;
  MUINT32 i4NumCT_Lower = rCCMLower.CCM_CT_VALID_NUM;
  MUINT16 N = rColorInfo.CCM_ACC;
  // MUINT16 N = 9;
  MUINT8 M = 3;
  float LV_BRatio;
  float* BRatio = new float[2];
  MINT32 a = 0, b = 0, c = 0;

  // rVer = g_Smooth_CCM_Ver;


  bSmoothCCM_Debug = mtk::isphal::GET_PROP("vendor.debug.smooth_ccm.enable", 0);
  bSmoothCCM_Setting = mtk::isphal::GET_PROP(
    "vendor.debug.smooth_ccm.manual_setting", 0);
  bSmoothCCM_default = mtk::isphal::GET_PROP(
    "vendor.debug.smooth_ccm.default", 0);
  bSmoothCCM_coef = mtk::isphal::GET_PROP("vendor.debug.smooth_ccm.coef", 0);

  maxInt = (1 << (M + N));
  compInt = (maxInt << 1);
  ccm_float_int = (1 << N);  // CCM_ACC = 1.M.N

  vCurrent.i4R = rColorInfo.AWB_NoPrefGain[0];
  vCurrent.i4G = rColorInfo.AWB_NoPrefGain[1];
  vCurrent.i4B = rColorInfo.AWB_NoPrefGain[2];

  a = rCCMUpper.CCM_COEF1;
  b = rCCMUpper.CCM_COEF2;
  c = rCCMUpper.CCM_COEF3;

  COLOR_LOG_IF(bSmoothCCM_Debug, "CCM ACC = %d\n", N);
  COLOR_LOG_IF(bSmoothCCM_Debug, "Input AWB Gain = (%d, %d, %d)\n",
               vCurrent.i4R, vCurrent.i4G, vCurrent.i4B);
  COLOR_LOG_IF(bSmoothCCM_Debug, "Real LV = %d\n", u4RealLV);
  COLOR_LOG_IF(bSmoothCCM_Debug, "Upper LV = %d\n", UpperLV);
  COLOR_LOG_IF(bSmoothCCM_Debug, "Lower LV = %d\n", LowerLV);
  COLOR_LOG_IF(bSmoothCCM_Debug, "Number of Upper CT = %d\n", i4NumCT_Upper);
  COLOR_LOG_IF(bSmoothCCM_Debug, "Number of Lower CT = %d\n", i4NumCT_Lower);
  COLOR_LOG_IF(bSmoothCCM_Debug, "Coef1, Coef2, Coef3 = %d, %d, %d\n", a, b, c);
  COLOR_LOG_IF(bSmoothCCM_Debug,
               "bSmoothCCM_Setting, bSmoothCCM_coef = %d, %d\n",
               bSmoothCCM_Setting, bSmoothCCM_coef);

  CCM_ParamParser(0, rCCMUpper, rCCM_Param, maxInt, compInt);
  CCM_ParamParser(1, rCCMLower, rCCM_Param, maxInt, compInt);
  AWB_ParamParser(rCCMUpper, rCCMLower, AWBGainUpper, AWBGainLower);

  if (bSmoothCCM_Setting == 1 && bSmoothCCM_coef == 0) {
    a = 1;
    b = 0;
    c = 0;
    COLOR_LOG_IF(bSmoothCCM_Debug,
                 "Manual Set mode 1 Coef1, Coef2, Coef3 = %d, %d, %d\n", a, b,
                 c);
  } else if (bSmoothCCM_Setting == 1 && bSmoothCCM_coef == 1) {
    a = 1;
    b = 1;
    c = 1;
    COLOR_LOG_IF(bSmoothCCM_Debug,
                 "Manual Set mode 2 Coef1, Coef2, Coef3 = %d, %d, %d\n", a, b,
                 c);
  } else {
    if (HQC_Flag == 1) {
      a = 1;
      b = 0;
      c = 0;
      COLOR_LOG_IF(bSmoothCCM_Debug,
                   "High Quality Capture Coef1, Coef2, Coef3 = %d, %d, %d\n", a,
                   b, c);
    } else {
      a = rCCMUpper.CCM_COEF1;
      b = rCCMUpper.CCM_COEF2;
      c = rCCMUpper.CCM_COEF3;
      COLOR_LOG_IF(bSmoothCCM_Debug,
                   "DB setting Coef1, Coef2, Coef3 = %d, %d, %d\n", a, b, c);
    }
  }

  COLOR_LOG_IF(
      bSmoothCCM_Debug,
      "DB: LV_[%d]_CT0_rCCM_Param = (%d, %d, %d, %d, %d, %d, %d, %d, %d)\n",
      UpperLV, rCCMUpper.CCM_CNV0_00, rCCMUpper.CCM_CNV0_01,
      rCCMUpper.CCM_CNV0_02, rCCMUpper.CCM_CNV0_10, rCCMUpper.CCM_CNV0_11,
      rCCMUpper.CCM_CNV0_12, rCCMUpper.CCM_CNV0_20, rCCMUpper.CCM_CNV0_21,
      rCCMUpper.CCM_CNV0_22);
  COLOR_LOG_IF(
      bSmoothCCM_Debug,
      "DB: LV_[%d]_CT1_rCCM_Param = (%d, %d, %d, %d, %d, %d, %d, %d, %d)\n",
      UpperLV, rCCMUpper.CCM_CNV1_00, rCCMUpper.CCM_CNV1_01,
      rCCMUpper.CCM_CNV1_02, rCCMUpper.CCM_CNV1_10, rCCMUpper.CCM_CNV1_11,
      rCCMUpper.CCM_CNV1_12, rCCMUpper.CCM_CNV1_20, rCCMUpper.CCM_CNV1_21,
      rCCMUpper.CCM_CNV1_22);
  COLOR_LOG_IF(
      bSmoothCCM_Debug,
      "DB: [%d]_CT2_rCCM_Param = (%d, %d, %d, %d, %d, %d, %d, %d, %d)\n",
      UpperLV, rCCMUpper.CCM_CNV2_00, rCCMUpper.CCM_CNV2_01,
      rCCMUpper.CCM_CNV2_02, rCCMUpper.CCM_CNV2_10, rCCMUpper.CCM_CNV2_11,
      rCCMUpper.CCM_CNV2_12, rCCMUpper.CCM_CNV2_20, rCCMUpper.CCM_CNV2_21,
      rCCMUpper.CCM_CNV2_22);
  COLOR_LOG_IF(
      bSmoothCCM_Debug,
      "DB: [%d]_CT3_rCCM_Param = (%d, %d, %d, %d, %d, %d, %d, %d, %d)\n",
      UpperLV, rCCMUpper.CCM_CNV3_00, rCCMUpper.CCM_CNV3_01,
      rCCMUpper.CCM_CNV3_02, rCCMUpper.CCM_CNV3_10, rCCMUpper.CCM_CNV3_11,
      rCCMUpper.CCM_CNV3_12, rCCMUpper.CCM_CNV3_20, rCCMUpper.CCM_CNV3_21,
      rCCMUpper.CCM_CNV3_22);
  COLOR_LOG_IF(
      bSmoothCCM_Debug,
      "DB: [%d]_CT4_rCCM_Param = (%d, %d, %d, %d, %d, %d, %d, %d, %d)\n",
      UpperLV, rCCMUpper.CCM_CNV4_00, rCCMUpper.CCM_CNV4_01,
      rCCMUpper.CCM_CNV4_02, rCCMUpper.CCM_CNV4_10, rCCMUpper.CCM_CNV4_11,
      rCCMUpper.CCM_CNV4_12, rCCMUpper.CCM_CNV4_20, rCCMUpper.CCM_CNV4_21,
      rCCMUpper.CCM_CNV4_22);

  COLOR_LOG_IF(
      bSmoothCCM_Debug,
      "LV_[%d]_CT0_rCCM_Param = (%d, %d, %d, %d, %d, %d, %d, %d, %d)\n",
      UpperLV, rCCM_Param.M11[0][0], rCCM_Param.M12[0][0], rCCM_Param.M13[0][0],
      rCCM_Param.M21[0][0], rCCM_Param.M22[0][0], rCCM_Param.M23[0][0],
      rCCM_Param.M31[0][0], rCCM_Param.M32[0][0], rCCM_Param.M33[0][0]);
  COLOR_LOG_IF(
      bSmoothCCM_Debug,
      "LV_[%d]_CT1_rCCM_Param = (%d, %d, %d, %d, %d, %d, %d, %d, %d)\n",
      UpperLV, rCCM_Param.M11[0][1], rCCM_Param.M12[0][1], rCCM_Param.M13[0][1],
      rCCM_Param.M21[0][1], rCCM_Param.M22[0][1], rCCM_Param.M23[0][1],
      rCCM_Param.M31[0][1], rCCM_Param.M32[0][1], rCCM_Param.M33[0][1]);
  COLOR_LOG_IF(
      bSmoothCCM_Debug,
      "LV_[%d]_CT2_rCCM_Param = (%d, %d, %d, %d, %d, %d, %d, %d, %d)\n",
      UpperLV, rCCM_Param.M11[0][2], rCCM_Param.M12[0][2], rCCM_Param.M13[0][2],
      rCCM_Param.M21[0][2], rCCM_Param.M22[0][2], rCCM_Param.M23[0][2],
      rCCM_Param.M31[0][2], rCCM_Param.M32[0][2], rCCM_Param.M33[0][2]);
  COLOR_LOG_IF(
      bSmoothCCM_Debug,
      "LV_[%d]_CT3_rCCM_Param = (%d, %d, %d, %d, %d, %d, %d, %d, %d)\n",
      UpperLV, rCCM_Param.M11[0][3], rCCM_Param.M12[0][3], rCCM_Param.M13[0][3],
      rCCM_Param.M21[0][3], rCCM_Param.M22[0][3], rCCM_Param.M23[0][3],
      rCCM_Param.M31[0][3], rCCM_Param.M32[0][3], rCCM_Param.M33[0][3]);
  COLOR_LOG_IF(
      bSmoothCCM_Debug,
      "LV_[%d]_CT4_rCCM_Param = (%d, %d, %d, %d, %d, %d, %d, %d, %d)\n",
      UpperLV, rCCM_Param.M11[0][4], rCCM_Param.M12[0][4], rCCM_Param.M13[0][4],
      rCCM_Param.M21[0][4], rCCM_Param.M22[0][4], rCCM_Param.M23[0][4],
      rCCM_Param.M31[0][4], rCCM_Param.M32[0][4], rCCM_Param.M33[0][4]);
  COLOR_LOG_IF(
      bSmoothCCM_Debug,
      "LV_[%d]_CT5_rCCM_Param = (%d, %d, %d, %d, %d, %d, %d, %d, %d)\n",
      UpperLV, rCCM_Param.M11[0][5], rCCM_Param.M12[0][5], rCCM_Param.M13[0][5],
      rCCM_Param.M21[0][5], rCCM_Param.M22[0][5], rCCM_Param.M23[0][5],
      rCCM_Param.M31[0][5], rCCM_Param.M32[0][5], rCCM_Param.M33[0][5]);
  COLOR_LOG_IF(
      bSmoothCCM_Debug,
      "LV_[%d]_CT6_rCCM_Param = (%d, %d, %d, %d, %d, %d, %d, %d, %d)\n",
      UpperLV, rCCM_Param.M11[0][6], rCCM_Param.M12[0][6], rCCM_Param.M13[0][6],
      rCCM_Param.M21[0][6], rCCM_Param.M22[0][6], rCCM_Param.M23[0][6],
      rCCM_Param.M31[0][6], rCCM_Param.M32[0][6], rCCM_Param.M33[0][6]);
  COLOR_LOG_IF(
      bSmoothCCM_Debug,
      "LV_[%d]_CT7_rCCM_Param = (%d, %d, %d, %d, %d, %d, %d, %d, %d)\n",
      UpperLV, rCCM_Param.M11[0][7], rCCM_Param.M12[0][7], rCCM_Param.M13[0][7],
      rCCM_Param.M21[0][7], rCCM_Param.M22[0][7], rCCM_Param.M23[0][7],
      rCCM_Param.M31[0][7], rCCM_Param.M32[0][7], rCCM_Param.M33[0][7]);
  COLOR_LOG_IF(
      bSmoothCCM_Debug,
      "LV_[%d]_CT8_rCCM_Param = (%d, %d, %d, %d, %d, %d, %d, %d, %d)\n",
      UpperLV, rCCM_Param.M11[0][8], rCCM_Param.M12[0][8], rCCM_Param.M13[0][8],
      rCCM_Param.M21[0][8], rCCM_Param.M22[0][8], rCCM_Param.M23[0][8],
      rCCM_Param.M31[0][8], rCCM_Param.M32[0][8], rCCM_Param.M33[0][8]);
  COLOR_LOG_IF(
      bSmoothCCM_Debug,
      "LV_[%d]_CT9_rCCM_Param = (%d, %d, %d, %d, %d, %d, %d, %d, %d)\n",
      UpperLV, rCCM_Param.M11[0][9], rCCM_Param.M12[0][9], rCCM_Param.M13[0][9],
      rCCM_Param.M21[0][9], rCCM_Param.M22[0][9], rCCM_Param.M23[0][9],
      rCCM_Param.M31[0][9], rCCM_Param.M32[0][9], rCCM_Param.M33[0][9]);
  // CCM NVRAM for LowerIdx
  COLOR_LOG_IF(
      bSmoothCCM_Debug,
      "LV_[%d]_CT0_rCCM_Param = (%d, %d, %d, %d, %d, %d, %d, %d, %d)\n",
      LowerLV, rCCM_Param.M11[1][0], rCCM_Param.M12[1][0], rCCM_Param.M13[1][0],
      rCCM_Param.M21[1][0], rCCM_Param.M22[1][0], rCCM_Param.M23[1][0],
      rCCM_Param.M31[1][0], rCCM_Param.M32[1][0], rCCM_Param.M33[1][0]);
  COLOR_LOG_IF(
      bSmoothCCM_Debug,
      "LV_[%d]_CT1_rCCM_Param = (%d, %d, %d, %d, %d, %d, %d, %d, %d)\n",
      LowerLV, rCCM_Param.M11[1][1], rCCM_Param.M12[1][1], rCCM_Param.M13[1][1],
      rCCM_Param.M21[1][1], rCCM_Param.M22[1][1], rCCM_Param.M23[1][1],
      rCCM_Param.M31[1][1], rCCM_Param.M32[1][1], rCCM_Param.M33[1][1]);
  COLOR_LOG_IF(
      bSmoothCCM_Debug,
      "LV_[%d]_CT2_rCCM_Param = (%d, %d, %d, %d, %d, %d, %d, %d, %d)\n",
      LowerLV, rCCM_Param.M11[1][2], rCCM_Param.M12[1][2], rCCM_Param.M13[1][2],
      rCCM_Param.M21[1][2], rCCM_Param.M22[1][2], rCCM_Param.M23[1][2],
      rCCM_Param.M31[1][2], rCCM_Param.M32[1][2], rCCM_Param.M33[1][2]);
  COLOR_LOG_IF(
      bSmoothCCM_Debug,
      "LV_[%d]_CT3_rCCM_Param = (%d, %d, %d, %d, %d, %d, %d, %d, %d)\n",
      LowerLV, rCCM_Param.M11[1][3], rCCM_Param.M12[1][3], rCCM_Param.M13[1][3],
      rCCM_Param.M21[1][3], rCCM_Param.M22[1][3], rCCM_Param.M23[1][3],
      rCCM_Param.M31[1][3], rCCM_Param.M32[1][3], rCCM_Param.M33[1][3]);
  COLOR_LOG_IF(
      bSmoothCCM_Debug,
      "LV_[%d]_CT4_rCCM_Param = (%d, %d, %d, %d, %d, %d, %d, %d, %d)\n",
      LowerLV, rCCM_Param.M11[1][4], rCCM_Param.M12[1][4], rCCM_Param.M13[1][4],
      rCCM_Param.M21[1][4], rCCM_Param.M22[1][4], rCCM_Param.M23[1][4],
      rCCM_Param.M31[1][4], rCCM_Param.M32[1][4], rCCM_Param.M33[1][4]);
  COLOR_LOG_IF(
      bSmoothCCM_Debug,
      "LV_[%d]_CT5_rCCM_Param = (%d, %d, %d, %d, %d, %d, %d, %d, %d)\n",
      LowerLV, rCCM_Param.M11[1][5], rCCM_Param.M12[1][5], rCCM_Param.M13[1][5],
      rCCM_Param.M21[1][5], rCCM_Param.M22[1][5], rCCM_Param.M23[1][5],
      rCCM_Param.M31[1][5], rCCM_Param.M32[1][5], rCCM_Param.M33[1][5]);
  COLOR_LOG_IF(
      bSmoothCCM_Debug,
      "LV_[%d]_CT6_rCCM_Param = (%d, %d, %d, %d, %d, %d, %d, %d, %d)\n",
      LowerLV, rCCM_Param.M11[1][6], rCCM_Param.M12[1][6], rCCM_Param.M13[1][6],
      rCCM_Param.M21[1][6], rCCM_Param.M22[1][6], rCCM_Param.M23[1][6],
      rCCM_Param.M31[1][6], rCCM_Param.M32[1][6], rCCM_Param.M33[1][6]);
  COLOR_LOG_IF(
      bSmoothCCM_Debug,
      "LV_[%d]_CT7_rCCM_Param = (%d, %d, %d, %d, %d, %d, %d, %d, %d)\n",
      LowerLV, rCCM_Param.M11[1][7], rCCM_Param.M12[1][7], rCCM_Param.M13[1][7],
      rCCM_Param.M21[1][7], rCCM_Param.M22[1][7], rCCM_Param.M23[1][7],
      rCCM_Param.M31[1][7], rCCM_Param.M32[1][7], rCCM_Param.M33[1][7]);
  COLOR_LOG_IF(
      bSmoothCCM_Debug,
      "LV_[%d]_CT8_rCCM_Param = (%d, %d, %d, %d, %d, %d, %d, %d, %d)\n",
      LowerLV, rCCM_Param.M11[1][8], rCCM_Param.M12[1][8], rCCM_Param.M13[1][8],
      rCCM_Param.M21[1][8], rCCM_Param.M22[1][8], rCCM_Param.M23[1][8],
      rCCM_Param.M31[1][8], rCCM_Param.M32[1][8], rCCM_Param.M33[1][8]);
  COLOR_LOG_IF(
      bSmoothCCM_Debug,
      "LV_[%d]_CT9_rCCM_Param = (%d, %d, %d, %d, %d, %d, %d, %d, %d)\n",
      LowerLV, rCCM_Param.M11[1][9], rCCM_Param.M12[1][9], rCCM_Param.M13[1][9],
      rCCM_Param.M21[1][9], rCCM_Param.M22[1][9], rCCM_Param.M23[1][9],
      rCCM_Param.M31[1][9], rCCM_Param.M32[1][9], rCCM_Param.M33[1][9]);
  // AWBGain NVRAM for UpperIdx
  COLOR_LOG_IF(bSmoothCCM_Debug, "LV_[%d]_CT0_AWBgain = (%d, %d, %d)\n",
               UpperLV, AWBGainUpper[0].i4R, AWBGainUpper[0].i4G,
               AWBGainUpper[0].i4B);
  COLOR_LOG_IF(bSmoothCCM_Debug, "LV_[%d]_CT1_AWBgain = (%d, %d, %d)\n",
               UpperLV, AWBGainUpper[1].i4R, AWBGainUpper[1].i4G,
               AWBGainUpper[1].i4B);
  COLOR_LOG_IF(bSmoothCCM_Debug, "LV_[%d]_CT2_AWBgain = (%d, %d, %d)\n",
               UpperLV, AWBGainUpper[2].i4R, AWBGainUpper[2].i4G,
               AWBGainUpper[2].i4B);
  COLOR_LOG_IF(bSmoothCCM_Debug, "LV_[%d]_CT3_AWBgain = (%d, %d, %d)\n",
               UpperLV, AWBGainUpper[3].i4R, AWBGainUpper[3].i4G,
               AWBGainUpper[3].i4B);
  COLOR_LOG_IF(bSmoothCCM_Debug, "LV_[%d]_CT4_AWBgain = (%d, %d, %d)\n",
               UpperLV, AWBGainUpper[4].i4R, AWBGainUpper[4].i4G,
               AWBGainUpper[4].i4B);
  COLOR_LOG_IF(bSmoothCCM_Debug, "LV_[%d]_CT5_AWBgain = (%d, %d, %d)\n",
               UpperLV, AWBGainUpper[5].i4R, AWBGainUpper[5].i4G,
               AWBGainUpper[5].i4B);
  COLOR_LOG_IF(bSmoothCCM_Debug, "LV_[%d]_CT6_AWBgain = (%d, %d, %d)\n",
               UpperLV, AWBGainUpper[6].i4R, AWBGainUpper[6].i4G,
               AWBGainUpper[6].i4B);
  COLOR_LOG_IF(bSmoothCCM_Debug, "LV_[%d]_CT7_AWBgain = (%d, %d, %d)\n",
               UpperLV, AWBGainUpper[7].i4R, AWBGainUpper[7].i4G,
               AWBGainUpper[7].i4B);
  COLOR_LOG_IF(bSmoothCCM_Debug, "LV_[%d]_CT8_AWBgain = (%d, %d, %d)\n",
               UpperLV, AWBGainUpper[8].i4R, AWBGainUpper[8].i4G,
               AWBGainUpper[8].i4B);
  COLOR_LOG_IF(bSmoothCCM_Debug, "LV_[%d]_CT9_AWBgain = (%d, %d, %d)\n",
               UpperLV, AWBGainUpper[9].i4R, AWBGainUpper[9].i4G,
               AWBGainUpper[9].i4B);
  // AWBGain NVRAM for LowerIdx
  COLOR_LOG_IF(bSmoothCCM_Debug, "LV_[%d]_CT0_AWBgain = (%d, %d, %d)\n",
               LowerLV, AWBGainLower[0].i4R, AWBGainLower[0].i4G,
               AWBGainLower[0].i4B);
  COLOR_LOG_IF(bSmoothCCM_Debug, "LV_[%d]_CT1_AWBgain = (%d, %d, %d)\n",
               LowerLV, AWBGainLower[1].i4R, AWBGainLower[1].i4G,
               AWBGainLower[1].i4B);
  COLOR_LOG_IF(bSmoothCCM_Debug, "LV_[%d]_CT2_AWBgain = (%d, %d, %d)\n",
               LowerLV, AWBGainLower[2].i4R, AWBGainLower[2].i4G,
               AWBGainLower[2].i4B);
  COLOR_LOG_IF(bSmoothCCM_Debug, "LV_[%d]_CT3_AWBgain = (%d, %d, %d)\n",
               LowerLV, AWBGainLower[3].i4R, AWBGainLower[3].i4G,
               AWBGainLower[3].i4B);
  COLOR_LOG_IF(bSmoothCCM_Debug, "LV_[%d]_CT4_AWBgain = (%d, %d, %d)\n",
               LowerLV, AWBGainLower[4].i4R, AWBGainLower[4].i4G,
               AWBGainLower[4].i4B);
  COLOR_LOG_IF(bSmoothCCM_Debug, "LV_[%d]_CT5_AWBgain = (%d, %d, %d)\n",
               LowerLV, AWBGainLower[5].i4R, AWBGainLower[5].i4G,
               AWBGainLower[5].i4B);
  COLOR_LOG_IF(bSmoothCCM_Debug, "LV_[%d]_CT6_AWBgain = (%d, %d, %d)\n",
               LowerLV, AWBGainLower[6].i4R, AWBGainLower[6].i4G,
               AWBGainLower[6].i4B);
  COLOR_LOG_IF(bSmoothCCM_Debug, "LV_[%d]_CT7_AWBgain = (%d, %d, %d)\n",
               LowerLV, AWBGainLower[7].i4R, AWBGainLower[7].i4G,
               AWBGainLower[7].i4B);
  COLOR_LOG_IF(bSmoothCCM_Debug, "LV_[%d]_CT8_AWBgain = (%d, %d, %d)\n",
               LowerLV, AWBGainLower[8].i4R, AWBGainLower[8].i4G,
               AWBGainLower[8].i4B);
  COLOR_LOG_IF(bSmoothCCM_Debug, "LV_[%d]_CT9_AWBgain = (%d, %d, %d)\n",
               LowerLV, AWBGainLower[9].i4R, AWBGainLower[9].i4G,
               AWBGainLower[9].i4B);

  if (vCurrent.i4B > AWBGainUpper[0].i4B &&
      vCurrent.i4R < AWBGainUpper[0].i4R) {
    vCurrent.i4B = AWBGainUpper[0].i4B;
    vCurrent.i4R = AWBGainUpper[0].i4R;
    COLOR_LOG_IF(bSmoothCCM_Debug, "[%s()] Gain clipped at low CT\n",
                 __FUNCTION__);
  }
  if (vCurrent.i4B < AWBGainUpper[i4NumCT_Upper - 1].i4B &&
      vCurrent.i4R > AWBGainUpper[i4NumCT_Upper - 1].i4R) {
    vCurrent.i4B = AWBGainUpper[i4NumCT_Upper - 1].i4B;
    vCurrent.i4R = AWBGainUpper[i4NumCT_Upper - 1].i4R;
    COLOR_LOG_IF(bSmoothCCM_Debug, "[%s()] Gain Clipped at high CT\n",
                 __FUNCTION__);
  }

  for (int i = 0; i < 2; i++) {
    // M11
    temp_CCM[i].M11 = pSmoothCCM_Record[i].M11;
    // M12
    temp_CCM[i].M12 = pSmoothCCM_Record[i].M12;
    // M13
    temp_CCM[i].M13 = pSmoothCCM_Record[i].M13;
    // M21
    temp_CCM[i].M21 = pSmoothCCM_Record[i].M21;
    // M22
    temp_CCM[i].M22 = pSmoothCCM_Record[i].M22;
    // M23
    temp_CCM[i].M23 = pSmoothCCM_Record[i].M23;
    // M31
    temp_CCM[i].M31 = pSmoothCCM_Record[i].M31;
    // M32
    temp_CCM[i].M32 = pSmoothCCM_Record[i].M32;
    // M33
    temp_CCM[i].M33 = pSmoothCCM_Record[i].M33;
  }

  GainProjection(vCurrent, AWBGainUpper, rProj, BRatio, i4NumCT_Upper, &CtPos);
  Interpolation(rProj, M, N, 0, rCCM_Param, rCCM_Output_Upper, BRatio, CtPos,
                i4NumCT_Upper);

  GainProjection(vCurrent, AWBGainLower, rProj, BRatio, i4NumCT_Lower, &CtPos);
  Interpolation(rProj, M, N, 1, rCCM_Param, rCCM_Output_Lower, BRatio, CtPos,
                i4NumCT_Lower);

  delete[] BRatio;

  if (u4RealLV > UpperLV) {
    u4RealLV = UpperLV;
  }
  if (u4RealLV < LowerLV) {
    u4RealLV = LowerLV;
  }
  // LV blending by Upper and Lower sets
  LV_BRatio = static_cast<float>(u4RealLV - LowerLV) /
              static_cast<float>(UpperLV - LowerLV + 1);
  if (LV_BRatio > 1) {
    LV_BRatio = 1;
  }
  if (LV_BRatio < 0) {
    LV_BRatio = 0;
  }
  COLOR_LOG_IF(bSmoothCCM_Debug, "LowerLV CCM blending ratio = (%f)\n",
               (1 - LV_BRatio));

  rCCM_Output_Final.M12 =
      (MINT32)(static_cast<float>(rCCM_Output_Upper.M12 * LV_BRatio) +
               static_cast<float>(rCCM_Output_Lower.M12 * (1 - LV_BRatio)));
  rCCM_Output_Final.M13 =
      (MINT32)(static_cast<float>(rCCM_Output_Upper.M13 * LV_BRatio) +
               static_cast<float>(rCCM_Output_Lower.M13 * (1 - LV_BRatio)));
  rCCM_Output_Final.M21 =
      (MINT32)(static_cast<float>(rCCM_Output_Upper.M21 * LV_BRatio) +
               static_cast<float>(rCCM_Output_Lower.M21 * (1 - LV_BRatio)));
  rCCM_Output_Final.M23 =
      (MINT32)(static_cast<float>(rCCM_Output_Upper.M23 * LV_BRatio) +
               static_cast<float>(rCCM_Output_Lower.M23 * (1 - LV_BRatio)));
  rCCM_Output_Final.M31 =
      (MINT32)(static_cast<float>(rCCM_Output_Upper.M31 * LV_BRatio) +
               static_cast<float>(rCCM_Output_Lower.M31 * (1 - LV_BRatio)));
  rCCM_Output_Final.M32 =
      (MINT32)(static_cast<float>(rCCM_Output_Upper.M32 * LV_BRatio) +
               static_cast<float>(rCCM_Output_Lower.M32 * (1 - LV_BRatio)));

  rCCM_Output_Final.M11 =
      ccm_float_int - rCCM_Output_Final.M12 - rCCM_Output_Final.M13;
  rCCM_Output_Final.M22 =
      ccm_float_int - rCCM_Output_Final.M21 - rCCM_Output_Final.M23;
  rCCM_Output_Final.M33 =
      ccm_float_int - rCCM_Output_Final.M31 - rCCM_Output_Final.M32;

  COLOR_LOG_IF(
      bSmoothCCM_Debug,
      "Current CCM_Output = (%d, %d, %d, %d, %d, %d, %d, %d, %d)\n",
      rCCM_Output_Final.M11, rCCM_Output_Final.M12, rCCM_Output_Final.M13,
      rCCM_Output_Final.M21, rCCM_Output_Final.M22, rCCM_Output_Final.M23,
      rCCM_Output_Final.M31, rCCM_Output_Final.M32, rCCM_Output_Final.M33);

  rCCM_Output_Final.M12 = (MINT32)(a * rCCM_Output_Final.M12 +
                                   b * temp_CCM[0].M12 + c * temp_CCM[1].M12) /
                          (a + b + c);
  rCCM_Output_Final.M13 = (MINT32)(a * rCCM_Output_Final.M13 +
                                   b * temp_CCM[0].M13 + c * temp_CCM[1].M13) /
                          (a + b + c);
  rCCM_Output_Final.M21 = (MINT32)(a * rCCM_Output_Final.M21 +
                                   b * temp_CCM[0].M21 + c * temp_CCM[1].M21) /
                          (a + b + c);
  rCCM_Output_Final.M23 = (MINT32)(a * rCCM_Output_Final.M23 +
                                   b * temp_CCM[0].M23 + c * temp_CCM[1].M23) /
                          (a + b + c);
  rCCM_Output_Final.M31 = (MINT32)(a * rCCM_Output_Final.M31 +
                                   b * temp_CCM[0].M31 + c * temp_CCM[1].M31) /
                          (a + b + c);
  rCCM_Output_Final.M32 = (MINT32)(a * rCCM_Output_Final.M32 +
                                   b * temp_CCM[0].M32 + c * temp_CCM[1].M32) /
                          (a + b + c);

  rCCM_Output_Final.M11 +=
      ccm_float_int -
      (rCCM_Output_Final.M11 + rCCM_Output_Final.M12 + rCCM_Output_Final.M13);
  rCCM_Output_Final.M22 +=
      ccm_float_int -
      (rCCM_Output_Final.M21 + rCCM_Output_Final.M22 + rCCM_Output_Final.M23);
  rCCM_Output_Final.M33 +=
      ccm_float_int -
      (rCCM_Output_Final.M31 + rCCM_Output_Final.M32 + rCCM_Output_Final.M33);

  if (HQC_Flag == 1) {
    COLOR_LOG_IF(bSmoothCCM_Debug,
                 "CCM Final result does not save to history! \n");

  } else {
    temp_CCM[1].M11 = temp_CCM[0].M11;
    temp_CCM[1].M12 = temp_CCM[0].M12;
    temp_CCM[1].M13 = temp_CCM[0].M13;
    temp_CCM[1].M21 = temp_CCM[0].M21;
    temp_CCM[1].M22 = temp_CCM[0].M22;
    temp_CCM[1].M23 = temp_CCM[0].M23;
    temp_CCM[1].M31 = temp_CCM[0].M31;
    temp_CCM[1].M32 = temp_CCM[0].M32;
    temp_CCM[1].M33 = temp_CCM[0].M33;
    temp_CCM[0].M11 = rCCM_Output_Final.M11;
    temp_CCM[0].M12 = rCCM_Output_Final.M12;
    temp_CCM[0].M13 = rCCM_Output_Final.M13;
    temp_CCM[0].M21 = rCCM_Output_Final.M21;
    temp_CCM[0].M22 = rCCM_Output_Final.M22;
    temp_CCM[0].M23 = rCCM_Output_Final.M23;
    temp_CCM[0].M31 = rCCM_Output_Final.M31;
    temp_CCM[0].M32 = rCCM_Output_Final.M32;
    temp_CCM[0].M33 = rCCM_Output_Final.M33;
  }

  COLOR_LOG_IF(bSmoothCCM_Debug,
               "Temporal CCM 0 = (%d, %d, %d, %d, %d, %d, %d, %d, %d)\n",
               temp_CCM[0].M11, temp_CCM[0].M12, temp_CCM[0].M13,
               temp_CCM[0].M21, temp_CCM[0].M22, temp_CCM[0].M23,
               temp_CCM[0].M31, temp_CCM[0].M32, temp_CCM[0].M33);
  COLOR_LOG_IF(bSmoothCCM_Debug,
               "Temporal CCM 1 = (%d, %d, %d, %d, %d, %d, %d, %d, %d)\n",
               temp_CCM[1].M11, temp_CCM[1].M12, temp_CCM[1].M13,
               temp_CCM[1].M21, temp_CCM[1].M22, temp_CCM[1].M23,
               temp_CCM[1].M31, temp_CCM[1].M32, temp_CCM[1].M33);
  COLOR_LOG_IF(
      bSmoothCCM_Debug,
      "Final CCM_Output = (%d, %d, %d, %d, %d, %d, %d, %d, %d)\n",
      rCCM_Output_Final.M11, rCCM_Output_Final.M12, rCCM_Output_Final.M13,
      rCCM_Output_Final.M21, rCCM_Output_Final.M22, rCCM_Output_Final.M23,
      rCCM_Output_Final.M31, rCCM_Output_Final.M32, rCCM_Output_Final.M33);

  // Fill back temporal CCM
  for (int i = 0; i < 2; i++) {
    pSmoothCCM_Record[i].M11 = temp_CCM[i].M11;
    pSmoothCCM_Record[i].M12 = temp_CCM[i].M12;
    pSmoothCCM_Record[i].M13 = temp_CCM[i].M13;
    pSmoothCCM_Record[i].M21 = temp_CCM[i].M21;
    pSmoothCCM_Record[i].M22 = temp_CCM[i].M22;
    pSmoothCCM_Record[i].M23 = temp_CCM[i].M23;
    pSmoothCCM_Record[i].M31 = temp_CCM[i].M31;
    pSmoothCCM_Record[i].M32 = temp_CCM[i].M32;
    pSmoothCCM_Record[i].M33 = temp_CCM[i].M33;
  }
  // Final CCM output
  rCCMOutput.M11 = rCCM_Output_Final.M11;
  rCCMOutput.M12 = rCCM_Output_Final.M12;
  rCCMOutput.M13 = rCCM_Output_Final.M13;
  rCCMOutput.M21 = rCCM_Output_Final.M21;
  rCCMOutput.M22 = rCCM_Output_Final.M22;
  rCCMOutput.M23 = rCCM_Output_Final.M23;
  rCCMOutput.M31 = rCCM_Output_Final.M31;
  rCCMOutput.M32 = rCCM_Output_Final.M32;
  rCCMOutput.M33 = rCCM_Output_Final.M33;

  if (bSmoothCCM_default == 1) {
    rCCMOutput.M11 = 512;
    rCCMOutput.M12 = 0;
    rCCMOutput.M13 = 0;
    rCCMOutput.M21 = 0;
    rCCMOutput.M22 = 512;
    rCCMOutput.M23 = 0;
    rCCMOutput.M31 = 0;
    rCCMOutput.M32 = 0;
    rCCMOutput.M33 = 512;
    COLOR_LOG_IF(bSmoothCCM_Debug, "Manual Set CCM default value \n");
  }

  if (pExif_info) {
    pExif_info->CCM_ALGO_VER = g_Smooth_CCM_Ver;
    pExif_info->CCM_Param_VER = rCCMUpper.FW_SCCM_PARAM_VER;
    pExif_info->CCM_UpperLV = UpperLV;
    pExif_info->CCM_LowerLV = LowerLV;
    pExif_info->CCM_RealLV = u4RealLV;
    pExif_info->CCM_input_Rgain = vCurrent.i4R;
    pExif_info->CCM_input_Bgain = vCurrent.i4B;
    pExif_info->CCM_final_Rgain = rProj.i4R;
    pExif_info->CCM_final_Bgain = rProj.i4B;
    pExif_info->CCM_COEF1 = a;
    pExif_info->CCM_COEF2 = b;
    pExif_info->CCM_COEF3 = c;
    pExif_info->CCM_CNV_00 = rCCM_Output_Final.M11;
    pExif_info->CCM_CNV_01 = rCCM_Output_Final.M12;
    pExif_info->CCM_CNV_02 = rCCM_Output_Final.M13;
    pExif_info->CCM_CNV_10 = rCCM_Output_Final.M21;
    pExif_info->CCM_CNV_11 = rCCM_Output_Final.M22;
    pExif_info->CCM_CNV_12 = rCCM_Output_Final.M23;
    pExif_info->CCM_CNV_20 = rCCM_Output_Final.M31;
    pExif_info->CCM_CNV_21 = rCCM_Output_Final.M32;
    pExif_info->CCM_CNV_22 = rCCM_Output_Final.M33;
    pExif_info->CCM_SmoothCCM_flag = 1;
  }
}
// EOF
