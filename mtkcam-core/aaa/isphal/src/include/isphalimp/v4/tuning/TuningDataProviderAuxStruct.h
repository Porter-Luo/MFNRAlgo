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
/* MediaTek Inc. (C) 2020. All rights reserved.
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
 * ACKNOWLEDGES
 * THAT IT IS RECEIVER'S SOLE RESPONSIBILITY TO OBTAIN FROM ANY THIRD PARTY ALL
 * PROPER LICENSES
 * CONTAINED IN MEDIATEK SOFTWARE. MEDIATEK SHALL ALSO NOT BE RESPONSIBLE FOR
 * ANY MEDIATEK
 * SOFTWARE RELEASES MADE TO RECEIVER'S SPECIFICATION OR TO CONFORM TO A
 * PARTICULAR
 * STANDARD OR OPEN FORUM. RECEIVER'S SOLE AND EXCLUSIVE REMEDY AND MEDIATEK'S
 * ENTIRE AND
 * CUMULATIVE LIABILITY WITH RESPECT TO THE MEDIATEK SOFTWARE RELEASED HEREUNDER
 * WILL BE,
 * AT MEDIATEK'S OPTION, TO REVISE OR REPLACE THE MEDIATEK SOFTWARE AT ISSUE,
 * OR REFUND ANY SOFTWARE LICENSE FEES OR SERVICE CHARGE PAID BY RECEIVER TO
 * MEDIATEK FOR SUCH MEDIATEK SOFTWARE AT ISSUE.
 *
 * The following software/firmware and/or related documentation ("MediaTek
 * Software")
 * have been modified by MediaTek Inc. All revisions are subject to any
 * receiver's
 * applicable license agreements with MediaTek Inc.
 */
#ifndef AAA_ISPHAL_SRC_INCLUDE_ISPHALIMP_V4_TUNING_TUNINGDATAPROVIDERAUXSTRUCT_H_
#define AAA_ISPHAL_SRC_INCLUDE_ISPHALIMP_V4_TUNING_TUNINGDATAPROVIDERAUXSTRUCT_H_

// mtk / isphal
#include <ITuningDataProvider.h>
#include <ispblocks/IspBlockControls.h>
#include <tuning/TuningDataProvider_def.h>

// mtkcam
#include <mtkcam-interfaces/utils/std/ULog.h>

// stl
#include <memory>  // std::shared_ptr
#include <string>
#include <vector>
#include <map>
#include <deque>
#include "BasicModule/auto/isp/isp_db_Type.h"
#include "isp_interpInfo_db.h"

typedef struct {
  isp_fwaics_Param* fwaics_Param_LL;
  isp_fwaics_Param* fwaics_Param_UU;
  isp_fwaics_Param* fwaics_Param_LU;
  isp_fwaics_Param* fwaics_Param_UL;
  isp_csmcs_Param* csmcs_Param_Current;
  isp_aicsparam_Param* aicsparam_Param_Current;
  isp_aicolorparam_Param* aicolorparam_Param_Current;
  uint32_t UPPER_CT;
  uint32_t LOWER_CT;
  int32_t UPPER_LV;
  int32_t LOWER_LV;
  uint32_t INDEX_FWAICS_LV_LO_CT_LO;
  uint32_t INDEX_FWAICS_LV_LO_CT_UP;
  uint32_t INDEX_FWAICS_LV_UP_CT_LO;
  uint32_t INDEX_FWAICS_LV_UP_CT_UP;
  uint32_t INDEX_CSMCS;
  uint32_t INDEX_AICS_PARAM;
  uint32_t INDEX_AICOLOR_PARAM;
} CSMCS_DB_PARAM_T;

typedef struct {
  isp_fwaicolor_Param* fwaicolor_Param_LL;
  isp_fwaicolor_Param* fwaicolor_Param_UU;
  isp_fwaicolor_Param* fwaicolor_Param_LU;
  isp_fwaicolor_Param* fwaicolor_Param_UL;
  isp_aicolorparam_Param* aicolorparam_Param_Current;
  uint32_t UPPER_CT;
  uint32_t LOWER_CT;
  int32_t UPPER_LV;
  int32_t LOWER_LV;
  uint32_t INDEX_FWAICOLOR_LV_LO_CT_LO;
  uint32_t INDEX_FWAICOLOR_LV_LO_CT_UP;
  uint32_t INDEX_FWAICOLOR_LV_UP_CT_LO;
  uint32_t INDEX_FWAICOLOR_LV_UP_CT_UP;
  uint32_t INDEX_AICOLOR_PARAM;
} CSMC_DB_PARAM_T;

#endif  // AAA_ISPHAL_SRC_INCLUDE_ISPHALIMP_V4_TUNING_TUNINGDATAPROVIDERAUXSTRUCT_H_
