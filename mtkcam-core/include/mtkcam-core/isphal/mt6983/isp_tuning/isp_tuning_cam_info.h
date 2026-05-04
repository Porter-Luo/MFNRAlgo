/* Copyright Statement:
 *
 * This software/firmware and related documentation ("MediaTek Software") are
 * protected under relevant copyright laws. The information contained herein
 * is confidential and proprietary to MediaTek Inc. and/or its licensors.
 * Without the prior written permission of MediaTek inc. and/or its licensors,
 * any reproduction, modification, use or disclosure of MediaTek Software,
 * and information contained herein, in whole or in part, shall be strictly prohibited.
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
 * THIRD PARTY FOR ANY WARRANTY CLAIM RELATING THERETO. RECEIVER EXPRESSLY ACKNOWLEDGES
 * THAT IT IS RECEIVER'S SOLE RESPONSIBILITY TO OBTAIN FROM ANY THIRD PARTY ALL PROPER LICENSES
 * CONTAINED IN MEDIATEK SOFTWARE. MEDIATEK SHALL ALSO NOT BE RESPONSIBLE FOR ANY MEDIATEK
 * SOFTWARE RELEASES MADE TO RECEIVER'S SPECIFICATION OR TO CONFORM TO A PARTICULAR
 * STANDARD OR OPEN FORUM. RECEIVER'S SOLE AND EXCLUSIVE REMEDY AND MEDIATEK'S ENTIRE AND
 * CUMULATIVE LIABILITY WITH RESPECT TO THE MEDIATEK SOFTWARE RELEASED HEREUNDER WILL BE,
 * AT MEDIATEK'S OPTION, TO REVISE OR REPLACE THE MEDIATEK SOFTWARE AT ISSUE,
 * OR REFUND ANY SOFTWARE LICENSE FEES OR SERVICE CHARGE PAID BY RECEIVER TO
 * MEDIATEK FOR SUCH MEDIATEK SOFTWARE AT ISSUE.
 *
 * The following software/firmware and/or related documentation ("MediaTek Software")
 * have been modified by MediaTek Inc. All revisions are subject to any receiver's
 * applicable license agreements with MediaTek Inc.
 */
/********************************************************************************************
 *     LEGAL DISCLAIMER
 *
 *     (Header of MediaTek Software/Firmware Release or Documentation)
 *
 *     BY OPENING OR USING THIS FILE, BUYER HEREBY UNEQUIVOCALLY ACKNOWLEDGES AND AGREES
 *     THAT THE SOFTWARE/FIRMWARE AND ITS DOCUMENTATIONS ("MEDIATEK SOFTWARE") RECEIVED
 *     FROM MEDIATEK AND/OR ITS REPRESENTATIVES ARE PROVIDED TO BUYER ON AN "AS-IS" BASIS
 *     ONLY. MEDIATEK EXPRESSLY DISCLAIMS ANY AND ALL WARRANTIES, EXPRESS OR IMPLIED,
 *     INCLUDING BUT NOT LIMITED TO THE IMPLIED WARRANTIES OF MERCHANTABILITY, FITNESS FOR
 *     A PARTICULAR PURPOSE OR NONINFRINGEMENT. NEITHER DOES MEDIATEK PROVIDE ANY WARRANTY
 *     WHATSOEVER WITH RESPECT TO THE SOFTWARE OF ANY THIRD PARTY WHICH MAY BE USED BY,
 *     INCORPORATED IN, OR SUPPLIED WITH THE MEDIATEK SOFTWARE, AND BUYER AGREES TO LOOK
 *     ONLY TO SUCH THIRD PARTY FOR ANY WARRANTY CLAIM RELATING THERETO. MEDIATEK SHALL ALSO
 *     NOT BE RESPONSIBLE FOR ANY MEDIATEK SOFTWARE RELEASES MADE TO BUYER'S SPECIFICATION
 *     OR TO CONFORM TO A PARTICULAR STANDARD OR OPEN FORUM.
 *
 *     BUYER'S SOLE AND EXCLUSIVE REMEDY AND MEDIATEK'S ENTIRE AND CUMULATIVE LIABILITY WITH
 *     RESPECT TO THE MEDIATEK SOFTWARE RELEASED HEREUNDER WILL BE, AT MEDIATEK'S OPTION,
TO REVISE OR REPLACE THE MEDIATEK SOFTWARE AT ISSUE, OR REFUND ANY SOFTWARE LICENSE
 *     FEES OR SERVICE CHARGE PAID BY BUYER TO MEDIATEK FOR SUCH MEDIATEK SOFTWARE AT ISSUE.
 *
 *     THE TRANSACTION CONTEMPLATED HEREUNDER SHALL BE CONSTRUED IN ACCORDANCE WITH THE LAWS
 *     OF THE STATE OF CALIFORNIA, USA, EXCLUDING ITS CONFLICT OF LAWS PRINCIPLES.
 ************************************************************************************************/
#ifndef INCLUDE_MTKCAM_CORE_ISPHAL_MT6983_ISP_TUNING_ISP_TUNING_CAM_INFO_H_
#define INCLUDE_MTKCAM_CORE_ISPHAL_MT6983_ISP_TUNING_ISP_TUNING_CAM_INFO_H_

#include <mtkcam-interfaces/utils/TuningUtils/FileDumpNamingRule.h>
#include <debug_exif/dbg_isp_param.h>
#include <isp_tuning/isp_tuning.h>
#include <tuning/awb_flow_custom.h>
#include <tuning_mapping/cam_idx_struct_query.h>  // mapping_info

#include <algorithm>
#include <iterator>
#include <vector>
#include <string>
#include <mutex>  // std::mutex

#include "mtkcam-interfaces/def/UITypes.h"

namespace NSIspTuning {
/*******************************************************************************
*
*******************************************************************************/
struct interpolation_sys_info {
  uint32_t idx_iso_u[NVRAM_ISP_REGS_ISO_GROUP_NUM];
  uint32_t idx_iso_l[NVRAM_ISP_REGS_ISO_GROUP_NUM];
  uint32_t idx_ct_u;
  uint32_t idx_ct_l;
  uint32_t idx_lv_u;
  uint32_t idx_lv_l;
  uint32_t idx_zoom_u;
  uint32_t idx_zoom_l;
  uint32_t idx_ratio_u;
  uint32_t idx_ratio_l;
};

typedef struct _CAM_IDX_QRY_COMB_WITH_SYSTEM_INFO_ {
    CAM_IDX_QRY_COMB_ISP7 mapping_info;
    int i4Iso;
    int i4RealLightValue_x10;
    int cct;
    int i4ZoomRatio_x100;
    interpolation_sys_info int_info;

    _CAM_IDX_QRY_COMB_WITH_SYSTEM_INFO_()
        : i4Iso(100)
        , i4RealLightValue_x10(0)
        , cct(0)
        , i4ZoomRatio_x100(100) {
          int_info = {};
        }
} CAM_IDX_QRY_COMB_WITH_SYSTEM_INFO;

struct AllModuleQueryResult {
  int32_t idxBase[EModuleDB_NUM];
  int32_t isoGroup[EModuleDB_NUM];
  std::string scenario_name;
};

typedef enum {
  IDXCACHE_VALTYPE_CURRENT,
  IDXCACHE_VALTYPE_LOWERISO,
  IDXCACHE_VALTYPE_UPPERISO,
  IDXCACHE_VALTYPE_LOWERLV,
  IDXCACHE_VALTYPE_UPPERLV,
  IDXCACHE_VALTYPE_LOWERLV_LOWERCT,
  IDXCACHE_VALTYPE_LOWERLV_UPPERCT,
  IDXCACHE_VALTYPE_UPPERLV_LOWERCT,
  IDXCACHE_VALTYPE_UPPERLV_UPPERCT,
  IDXCACHE_VALTYPE_LOWERISO_LOWERZOOM,
  IDXCACHE_VALTYPE_LOWERISO_UPPERZOOM,
  IDXCACHE_VALTYPE_UPPERISO_LOWERZOOM,
  IDXCACHE_VALTYPE_UPPERISO_UPPERZOOM,
  IDXCACHE_VALTYPE_LOWERISO_LOWERRATIO,
  IDXCACHE_VALTYPE_LOWERISO_UPPERRATIO,
  IDXCACHE_VALTYPE_UPPERISO_LOWERRATIO,
  IDXCACHE_VALTYPE_UPPERISO_UPPERRATIO,
  IDXCACHE_VALTYPE_NUM
} IDXCACHE_VALTYPE;

/*******************************************************************************
*
*******************************************************************************/
};  // namespace NSIspTuning
#endif  // INCLUDE_MTKCAM_CORE_ISPHAL_MT6983_ISP_TUNING_ISP_TUNING_CAM_INFO_H_

