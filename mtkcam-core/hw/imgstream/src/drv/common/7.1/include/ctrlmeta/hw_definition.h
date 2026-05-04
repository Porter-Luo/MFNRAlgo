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
 * MediaTek Inc. (C) 2010. All rights reserved.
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

#ifndef HW_IMGSTREAM_SRC_DRV_COMMON_7_1_INCLUDE_CTRLMETA_HW_DEFINITION_H_
#define HW_IMGSTREAM_SRC_DRV_COMMON_7_1_INCLUDE_CTRLMETA_HW_DEFINITION_H_

#include <dip_meta.h>
#include <me_meta.h>
#include <me_mv_stats.h>
#include <pqdip_meta.h>
#include <stdio.h>
#include <stdlib.h>
#include <traw_meta.h>
#include <wpe_meta.h>
#include <adl_meta.h>

#include "ctrlmeta/common_ctrl.h"

/**
 * enum ModuleID
 *
 * Definition about HW Module (module based)
 * Only module defined before tdr max need to do tdr calculation
 */
typedef enum ModuleID {
  MODULE_WPE = 0,
  MODULE_ADL = 1,
  MODULE_TRAW = 2,
  MODULE_DIP = 3,
  MODULE_PQDIP = 4,
  MODULE_TDR_MAX = 5,
  MODULE_ME = MODULE_TDR_MAX,
  MODULE_MAX,
} ModuleID;

/**
 * enum HWID
 *
 * Definition about HW Set (HW based, it could be multiple hw set for a single
 * module) Only hw set defined before tdr max need to do tdr calculation and
 * direct link operation Note. max length of direct link table should be
 * HW_TDR_MAX
 */
typedef enum HWID {
  HW_WPE_EIS = 0,
  HW_WPE_TNR,
  HW_WPE_LITE,
  HW_ADL_A,
  HW_ADL_B,
  HW_TRAW,
  HW_LTRAW,
  HW_XTRAW,
  HW_DIP,
  HW_PQDIP_A,
  HW_PQDIP_B,
  HW_TDR_MAX,
  HW_ME = HW_TDR_MAX,
  HW_MAX,
} HWID;

/**
 *  @struct dltb_t
 *  @brief information for a HW(refer HWID) in direct link table
 *
 *  @var on         indicating the hw is on or not
 *  @var src_fmt    src image format in direct link path, for module to update
 * path selection
 *  @var src_wd     src image width in direct link path, for module to update
 * tpipe structure
 *  @var src_ht     src image height in direct link path, for module to update
 * tpipe structure
 */
struct dltb_t {
  int on;
  unsigned int src_fmt;
  unsigned int src_wd;
  unsigned int src_ht;
};

#endif  // HW_IMGSTREAM_SRC_DRV_COMMON_7_1_INCLUDE_CTRLMETA_HW_DEFINITION_H_
