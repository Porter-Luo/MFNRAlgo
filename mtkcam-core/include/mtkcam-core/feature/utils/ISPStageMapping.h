/* Copyright Statement:
 *
 * This software/firmware and related documentation ("MediaTek Software") are
 * protected under relevant copyright laws. The information contained herein
 * is confidential and proprietary to MediaTek Inc. and/or its licensors.
 * Without the prior written permission of MediaTek inc. and/or its licensors,
 * any reproduction, modification, use or disclosure of MediaTek Software,
 * and information contained herein, in whole or in part, shall be strictly prohibited.
 *
 * MediaTek Inc. (C) 2020. All rights reserved.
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
#ifndef INCLUDE_MTKCAM_CORE_FEATURE_UTILS_ISPSTAGEMAPPING_H_
#define INCLUDE_MTKCAM_CORE_FEATURE_UTILS_ISPSTAGEMAPPING_H_

#include <stdint.h>

class ISPStageMapping;
extern ISPStageMapping* getStageMappingImpl() __attribute__((weak));

class ISPStageMapping {
 public:
    static const uint32_t INVALID_STAGE = (uint32_t)(-1);
    static const uint32_t INVALID_ACTION = (uint32_t)(-1);
    static const uint8_t INVALID_BS = (uint8_t)(-1);
    enum P2Stage {
        S_DS_3rd,
        S_DS_3rd_RAW,
        S_DS_F1,
        S_WPE_ME_L0,
        S_WPE_DS_ME_L0,
        S_WPE_DS_ME_L0_L1,
        S_DS_ME_L0,
        S_DS_ME_L1,
        S_DS_PFT_ME_L1,
        S_ME_GYRO,
        S_ME_3PASS_MODE0,
        S_ME_MM,
        S_ME_3PASS_MODE1,
        S_ME_1PASS,
        S_ME_1PASS_MODE_3,
        S_ME_BATCH,
        S_ME_BATCH_MODE_3,
        S_ME_FWMVP,
        S_DS_HWMVP,
        S_CONF_DS,
        S_WPE_DS_CUR_F1,  // Current
        S_DS_CUR_F1,
        S_DS_CUR_F4,
        S_WPE_DS_PRE_F1,  // Previous
        S_DS_PRE_F4,
        S_DS_PRE_VBI,
        S_WPE_WEIGHT,
        S_WPE_NRX_F1,
        S_WPE_AISEG,
        S_DIP_IDI,  // Reconstruct
        S_DIP_REC_5,
        S_DIP_REC_4,
        S_DIP_REC_3,
        S_DIP_REC_2,
        S_DIP_REC_1,
        S_DIP_REC_1_BOK,
        S_DIP_REC_1_PFT,
        S_DIP_REC_1_PFT_BOK,
        S_DIP_REC_1_AICOLOR,
        S_DIP_REC_1_AICOLOR_BOK,
        S_DIP_REC_1_PFT_AICOLOR,
        S_DIP_REC_1_PFT_AICOLOR_BOK,
        S_DIP_REC_1_3LAYER,
        S_DIP_BOK_1_BOK,
        S_WPE_DIP_REC_0,
        S_WPE_DIP_REC_0_BOK,
        S_WPE_PQDIP_REC_0,
        S_WPE_PQDIP_REC_0_BOK,
        S_WPEX2_DIP_REC_0,
        S_WPEX2_PQDIP_REC_0,
        S_WPE_DIP_SS_REC_0,
        S_WPE_PQDIP_SS_REC_0,
        S_WPEX2_DIP_SS_REC_0,
        S_WPEX2_PQDIP_SS_REC_0,
        S_DIP_REC_5_VLPNR,
        S_DIP_REC_4_VLPNR,
        S_DIP_REC_3_VLPNR,
        S_DIP_REC_2_VLPNR,
        S_DIP_REC_1_VLPNR,
        S_DIP_REC_1_VLPNR_BOK,
        S_DIP_REC_1_PFT_VLPNR,
        S_DIP_REC_1_AICOLOR_VLPNR,
        S_DIP_REC_1_AICOLOR_VLPNR_BOK,
        S_DIP_REC_1_PFT_AICOLOR_VLPNR,
        S_DIP_BOK_1_VLPNR_BOK,
        S_DIP_REC_0_VLPNR,
        S_DIP_REC_0_VLPNR_BOK,
        S_PQDIP_REC_0_VLPNR,
        S_PQDIP_REC_0_VLPNR_BOK,
        S_WPE_DIP_REC_0_VLPNR,
        S_WPE_PQDIP_REC_0_VLPNR,
        S_PQDIP,
        S_WPE_PQDIP,
        S_DIP_1_LAYER_DEBUG,
        S_SW_DATA,
        S_DS_TNCS,
        S_DS_GAINMAP,
        S_WPE_AINR_FRAME,
        S_DS_R2Y,
        S_WPE_DS_R2Y,
        S_DS_MS,
        S_MAX_NUM,
        S_INVALID,
    };

    enum P2Action {
      ACT_PREVIEW,
      ACT_RECORD,
      ACT_INVALID,
    };

    enum TRType {
      TR,
      LTR,
      XTR,
      TR_INVALID,
    };

    static ISPStageMapping* getInstance() {
        static ISPStageMapping sDefault;
        return (getStageMappingImpl != (ISPStageMapping*(*)(void))0)
                  ? getStageMappingImpl() : &sDefault;
    }

    ISPStageMapping() {}
    virtual ~ISPStageMapping() {}

    virtual uint32_t mapP2Stage(P2Stage /*p2Stage*/) const {
        return INVALID_STAGE;
    }

    virtual uint32_t mapP2StageTR(P2Stage /*p2Stage*/,
                                  TRType /*trType*/) const {
        return INVALID_STAGE;
    }

    virtual uint32_t mapP2Action(P2Action /*p2Action*/) const {
        return INVALID_ACTION;
    }

    virtual uint8_t mapIsBS(P2Stage /*p2Stage*/) const {
        return INVALID_BS;
    }
};
#endif  // INCLUDE_MTKCAM_CORE_FEATURE_UTILS_ISPSTAGEMAPPING_H_

