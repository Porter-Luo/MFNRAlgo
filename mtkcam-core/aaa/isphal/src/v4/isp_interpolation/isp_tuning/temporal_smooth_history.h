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
#include <cstdint>
#ifndef AAA_ISPHAL_SRC_V4_ISP_INTERPOLATION_ISP_TUNING_TEMPORAL_SMOOTH_HISTORY_H_
#define AAA_ISPHAL_SRC_V4_ISP_INTERPOLATION_ISP_TUNING_TEMPORAL_SMOOTH_HISTORY_H_

#include <BasicModule/auto/isp/isp_db_Type.h>
#include <camera_custom_nvram.h>

// at least 2 bytes required to enable module history

struct AKS_history {
};
struct BPC_BPC_history {
};
struct BPC_CT_history {
};
struct BPC_PDC_history {
};
struct CNR_CNR_history {
};
struct BOK_history {
};
struct CNR_ABF_history {
};
struct EE_history {
    uint32_t frameNum;
    isp_ee_Param ee_Param;
};
struct DM_history {
    uint32_t frameNum;
    isp_dm_Param dm_Param;
};
struct FRZ_history {
};
struct FW_FUS_history {
};
struct FW_FUS_CFG_history {
};
struct FW_RA_history {
};
struct OBC_history {
};
struct FW_OBC_history {
};
struct FW_OBC_PN_history {
};
struct DRZF2N_history {
};
struct SW_DRZH2N_history {
};
struct DRZS4N_history {
};
struct DRZS8T_history {
};
struct RZH4N6T_history {
};
struct QBPC_history {
};
struct NBPC_history {
};
struct HDBPC_history {
};
struct HDRM_history {
};
struct NRM_history {
};
struct QRM_history {
};
struct REC_history {
};
struct SNR_history {
    uint32_t frameNum;
    isp_snr_Param snr_Param;
};
struct SNRS_history {
};
struct TDSHP_history {
};
struct TDSHP_HFG_history {
};
struct SW_TNR_history {
    uint32_t frameNum;
    isp_swtnr_Param swtnr_Param;
};
struct FW_ME_history {
    uint32_t frameNum;
    isp_fwme_Param fwme_Param;
};
struct FW_ME_CFG_BI_history {
};
struct FW_MM_history {
};
struct HW_MM_history {
};
struct MSYUV_MSSNR_history {
};
struct MSYUV_MSSNRS_history {
};
struct MSYUV_MSCNR_history {
};
struct MSYUV_MSCCR_history {
};
struct MSYUV_MSABF_history {
};
struct MSYUV_MSCNT_history {
};
struct MSYUV_MSEE_history {
};
struct MSYUV_DRZ8T_history {
};
struct MSYUV_URZ6T_history {
};

#endif  // AAA_ISPHAL_SRC_V4_ISP_INTERPOLATION_ISP_TUNING_TEMPORAL_SMOOTH_HISTORY_H_
