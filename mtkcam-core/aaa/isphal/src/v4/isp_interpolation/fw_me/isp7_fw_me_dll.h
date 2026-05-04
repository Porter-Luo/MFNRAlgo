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

/*__ISP7_FW_ME_DLL_H__*/
#ifndef AAA_ISPHAL_SRC_V4_ISP_INTERPOLATION_FW_ME_ISP7_FW_ME_DLL_H_
#define AAA_ISPHAL_SRC_V4_ISP_INTERPOLATION_FW_ME_ISP7_FW_ME_DLL_H_

#include <aaahal/source/Hal3A/utils/property_utils.h>
#include <mtkcam-interfaces/utils/std/ULog.h>
#include <mtkcam-core/isphal/FW_ME_FST_struct.h>
// sw top control
#include <tuning_mapping/cam_idx_struct_sw_top_ctrl.h>
#include "BasicModule/auto/isp/isp_db_Type.h"
#include "HW_ME_TUNING.h"
#include "FW_ME_TCY_FST_struct.h"


#if (defined(linux) || defined(__linux))
#define FW_ME_DLL_API
#else
#pragma once
#ifdef FW_ME_DLL_EXPORTS
#define FW_ME_DLL_API __declspec(dllexport)
#else
#define FW_ME_DLL_API __declspec(dllimport)
#endif
#endif

#define FWME_LOG_IF(cond, ...) \
    do { if ( (cond) ) { CAM_ULOGMD(__VA_ARGS__); } } \
while(0) \

typedef union {
    struct {
        MUINT32 v1;
        MUINT32 v2;
        MUINT32 v3;
        MUINT32 v4;
    };
    enum { COUNT = 4 };
    MUINT32 wpe_bw[COUNT];
} WPE_FST;

typedef union {
    struct {
        MINT32 glb_mvx;
        MINT32 glb_mvy;
        MINT32 still_camera;
        MUINT32 glb_conf;
        MINT32 glb_inlier_rto;
        MINT32 glb_inlier_cnt;
    };
    MUINT32 set[20];
} FB_FST;

typedef struct _TAG_MMG_RST {
    MINT32 COFF[8];
    MUINT32 INLIER_RTO[24];
    MUINT32 GLB_CONF;
} MMG_RST;

typedef union {
    struct {
        MUINT32 magicNum;
        MUINT32 mock_en;
        MUINT32 force_gmm_en;
    };
    MUINT32 set[10];
} fwme_system_info;

typedef struct _TAG_FW_ME_EXIF {
    isp_fwmecfgbs_Param me_cfg_bs;
    isp_fwmecfgbi_Param me_cfg_bi;
    NSIspTuning::SW_TOP_CONTROL_DATA_FW_ME me_stc;
    isp_fwme_Param me;
    fwme_system_info system_info;
    isp_fwicgyro_Param me_ic_gyro;
} FW_ME_EXIF;

extern "C" {
FW_ME_DLL_API void fw_me_entry(
    ISP_HW_ME_T* pHWME_REG,
    FW_ME_FST* pFWME_FST,
    const isp_fwme_Param* const pNVRAM_FW_ME,
    const isp_fwmecfgbi_Param* const pNVRAM_FW_ME_CFG_BI,
    const isp_fwmecfgbs_Param* const pNVRAM_FW_ME_CFG_BS,
    const isp_fwicgyro_Param* const pNVRAM_FW_IC_GYRO,
    const NSIspTuning::SW_TOP_CONTROL_DATA_FW_ME* const pSW_TOP_CONTROL_FW_ME,
    const MUINT32* const pHWME_FST_T_minus2_mode0,
    const MUINT32* const pHWME_FST_T_minus2_mode1,
    const MINT32* const pMMG_FST,
    const FW_ME_FST* const pFWME_FST_T_minus1,
    const FW_ME_TCY_FST_T* const pTCY_FST,
    const WPE_FST* const pWPE_FST,
    const fwme_system_info* const pfwme_system_info,
    FW_ME_EXIF* pEXIF);
}

#endif  // AAA_ISPHAL_SRC_V4_ISP_INTERPOLATION_FW_ME_ISP7_FW_ME_DLL_H_
