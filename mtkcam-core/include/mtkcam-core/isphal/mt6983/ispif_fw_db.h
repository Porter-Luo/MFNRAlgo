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
/* MediaTek Inc. (C) 2021. All rights reserved.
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
#ifndef INCLUDE_MTKCAM_CORE_ISPHAL_MT6983_ISPIF_FW_DB_H_
#define INCLUDE_MTKCAM_CORE_ISPHAL_MT6983_ISPIF_FW_DB_H_
#include "BasicModule/auto/isp/isp_db_Type.h"

// [DB] SmoothColor DB structure for MT8195
typedef struct {
  const isp_fdcolor_Param* FD_COLOR;            // FD color param
  const isp_c3dlut_Param* C3D_TBL;              // HW C3D table
  const isp_color_Param* COLOR_TBL;             // HW color param
  const isp_fwcolor_Param* FW_COLOR_ENG;        // FW color enginge param
  const isp_fwcolorsat_Param* FW_COLORSAT_ENG;  // FW color_sat enginge param
  const isp_fwlmc_Param* FW_LMC_ENG;            // FW LMC engine param
} ISP_DB_COLOR_STRUCT;

// [DB] SmoothColor DB structure for MT6983 and after
typedef struct {
  const isp_fdcolor_Param* FD_COLOR;            // FD color param
  const isp_c3dlut_Param* C3D_TBL;              // HW C3D 9x9x9 table
  const isp_c3dlut17_Param* C3D_TBL_17;         // HW C3D 17x17x17 table
  const isp_color_Param* COLOR_TBL;             // HW color param
  const isp_fwcolor_Param* FW_COLOR_ENG;        // FW color enginge param
  const isp_fwcolorsat_Param* FW_COLORSAT_ENG;  // FW color_sat enginge param
  const isp_fwlmc_Param* FW_LMC_ENG;            // FW LMC engine param
} ISP_DB_COLOR_2MODE_STRUCT;

// SmoothColor Results Record Previous - sw reg
typedef struct {
  isp_fwcolor_Param pSmoothFWCOLOR_Prv;        // FW color enginge param
  isp_fwcolorsat_Param pSmoothFWCOLORSAT_Prv;  // FW color_sat enginge param
  isp_fwlmc_Param pSmoothFWLMC_Prv;            // FW LMC engine param
} ISP_COLOR_SWREG_PREV_STRUCT;

typedef struct {
  MUINT32 u4UpperCT;                       // Upper CT
  MUINT32 u4LowerCT;                       // Lower CT
  MINT32 i4UpperLV;                        // Upper LV
  MINT32 i4LowerLV;                        // Lower LC
  ISP_DB_COLOR_2MODE_STRUCT  PARAM_LL;
  ISP_DB_COLOR_2MODE_STRUCT  PARAM_UU;
  ISP_DB_COLOR_2MODE_STRUCT  PARAM_LU;
  ISP_DB_COLOR_2MODE_STRUCT  PARAM_UL;
  const isp_colorparam_Param* Para_Color;
} ISP_COLOW_FW_FUNCTION_DB_PARAM_T;

#endif  // INCLUDE_MTKCAM_CORE_ISPHAL_MT6983_ISPIF_FW_DB_H_
