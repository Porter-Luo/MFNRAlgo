/* Copyright Statement:
 *
 * This software/firmware and related documentation ("MediaTek Software") are
 * protected under relevant copyright laws. The information contained herein
 * is confidential and proprietary to MediaTek Inc. and/or its licensors.
 * Without the prior written permission of MediaTek inc. and/or its licensors,
 * any reproduction, modification, use or disclosure of MediaTek Software,
 * and information contained herein, in whole or in part, shall be strictly prohibited.
 *
 * MediaTek Inc. (C) 2019. All rights reserved.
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

#include <mtkcam-core/feature/utils/ISPStageMapping.h>
#include "tuning_mapping/cam_idx_struct_ext.h"

class ISPStageMappingImpl : public ISPStageMapping {
 public:
  ISPStageMappingImpl() {}
  virtual ~ISPStageMappingImpl() {}
  virtual uint32_t mapP2Stage(ISPStageMapping::P2Stage p2Stage) const;
  virtual uint32_t mapP2StageTR(ISPStageMapping::P2Stage p2Stage,
                   TRType trType) const;
  virtual uint32_t mapP2Action(ISPStageMapping::P2Action p2Action) const;
  virtual uint8_t mapIsBS(ISPStageMapping::P2Stage p2Stage) const;
};

/* Define for getHelper function used */
ISPStageMapping* getStageMappingImpl() {
    static ISPStageMappingImpl sInst;
    return &sInst;
}

uint32_t ISPStageMappingImpl::mapP2Action(P2Action p2Action) const {
  switch (p2Action) {
    case ACT_PREVIEW:     return NSIspTuning::EAction_Preview;
    case ACT_RECORD:      return NSIspTuning::EAction_Video;
    default:              return NSIspTuning::EAction_Preview;
  }
}

#pragma push_macro("TUN")
#define TUN(stage) NSIspTuning::stage
uint32_t ISPStageMappingImpl::mapP2StageTR(ISPStageMapping::P2Stage p2Stage,
                                           TRType trType) const {
  switch (p2Stage) {
    case S_DS_3rd:            return TUN(EStage_TR_LTR_3rd);
    case S_DS_3rd_RAW:        return TUN(EStage_TR_LTR_3rd);
    case S_DS_F1:             return TUN(EStage_TR_LTR_3rd);
    case S_WPE_DS_ME_L0:      return TUN(EStage_WPE_TR_LTR_ME_L0);
    case S_WPE_DS_ME_L0_L1:   return TUN(EStage_WPE_TR_LTR_ME_L0_L1);
    case S_DS_ME_L0:          return TUN(EStage_TR_LTR_ME_L0);
    case S_DS_ME_L1:          return TUN(EStage_TR_LTR_ME_L1);
    case S_DS_PFT_ME_L1:      return TUN(EStage_TR_LTR_PFT_ME_L1);
    case S_DS_HWMVP:          return TUN(EStage_TR_LTR_DSMAP);
    case S_CONF_DS:           return TUN(EStage_TR_LTR_Y2Y_Conf);
    case S_WPE_DS_CUR_F1 :    return TUN(EStage_WPE_TR_LTR_Y2Y_F1_C);
    case S_DS_CUR_F1:         return TUN(EStage_TR_LTR_Y2Y_F1_C);
    case S_DS_CUR_F4:         return TUN(EStage_TR_LTR_Y2Y_F4_C);
    case S_WPE_DS_PRE_F1:     return TUN(EStage_WPE_TR_LTR_Y2Y_F1_P);
    case S_DS_PRE_F4:         return TUN(EStage_TR_LTR_Y2Y_F4_P);
    case S_DS_PRE_VBI:        return TUN(EStage_TR_LTR_VBI_P);
    case S_DS_TNCS:           return TUN(EStage_TR_TNCS);
    case S_DS_GAINMAP:        return TUN(EStage_TR_GAINMAP);
    case S_DS_R2Y:            return TUN(EStage_TR_R2Y_MS_NIL);
    case S_WPE_DS_R2Y:        return TUN(EStage_WPE_TR_R2Y_MS);
    default:                  return INVALID_STAGE;
  }
}

uint32_t ISPStageMappingImpl::mapP2Stage(
                            ISPStageMapping::P2Stage p2Stage) const {
  switch (p2Stage) {
    case S_ME_GYRO:           return TUN(EStage_INLINE_COMP_GYRO);
    case S_ME_3PASS_MODE0:    return TUN(EStage_ME_3PASS_MODE0);
    case S_ME_MM:             return TUN(EStage_ME_3PASS_FWMM);
    case S_ME_3PASS_MODE1:    return TUN(EStage_ME_3PASS_MODE1);
    case S_ME_1PASS:          return TUN(EStage_ME_1PASS_MODE2);
    case S_ME_1PASS_MODE_3:   return TUN(EStage_ME_1PASS_MODE3);
    case S_ME_BATCH:          return TUN(EStage_ME_BATCH_MODE2);
    case S_ME_BATCH_MODE_3:   return TUN(EStage_ME_BATCH_MODE3);
    case S_WPE_WEIGHT:        return TUN(EStage_WPE_WghtMap);
    case S_WPE_NRX_F1:        return TUN(EStage_WPE_NRX_F1);
    case S_WPE_AISEG:         return TUN(EStage_WPE_AISeg);
    case S_DIP_IDI:           return TUN(EStage_P2_IDI);
    case S_DIP_REC_5:         return TUN(EStage_P2_MS_F5);
    case S_DIP_REC_4:         return TUN(EStage_P2_MS_F4);
    case S_DIP_REC_3:         return TUN(EStage_P2_MS_F3);
    case S_DIP_REC_2:         return TUN(EStage_P2_MS_F2);
    case S_DIP_REC_1:                 return TUN(EStage_P2_MS_F1);
    case S_DIP_REC_1_BOK:             return TUN(EStage_P2_MS_F1_BOK);
    case S_DIP_REC_1_PFT:             return TUN(EStage_P2_MS_F1_PFT_ME_L0);
    case S_DIP_REC_1_PFT_BOK:         return TUN(EStage_P2_MS_F1_PFT_BOK);
    case S_DIP_REC_1_AICOLOR:         return TUN(EStage_P2_MS_F1_CSMCS);
    case S_DIP_REC_1_AICOLOR_BOK:     return TUN(EStage_P2_MS_F1_CSMCS_BOK);
    case S_DIP_REC_1_PFT_AICOLOR:     return TUN(EStage_P2_MS_F1_PFT_CSMCS);
    case S_DIP_REC_1_PFT_AICOLOR_BOK: return TUN(EStage_P2_MS_F1_PFT_CSMCS_BOK);
    case S_DIP_REC_1_3LAYER:          return TUN(EStage_P2_MS_F1);
    case S_DIP_BOK_1_BOK:             return TUN(EStage_P2_MS_B1_BOK);
    case S_WPE_DIP_REC_0:           return TUN(EStage_WPE_P2_MS_F0);
    case S_WPE_DIP_REC_0_BOK:       return TUN(EStage_WPE_P2_MS_F0_BOK);
    case S_WPE_PQDIP_REC_0:         return TUN(EStage_WPE_P2_PQDIP_MS_F0);
    case S_WPE_PQDIP_REC_0_BOK:     return TUN(EStage_WPE_P2_PQDIP_MS_F0_BOK);
    case S_WPEX2_DIP_REC_0:         return TUN(EStage_WPEx2_P2_MS_F0);
    case S_WPEX2_PQDIP_REC_0:       return TUN(EStage_WPEx2_P2_PQDIP_MS_F0);
    case S_WPE_DIP_SS_REC_0:        return TUN(EStage_WPE_P2_SS_F0);
    case S_WPE_PQDIP_SS_REC_0:      return TUN(EStage_WPE_P2_PQDIP_SS_F0);
    case S_WPEX2_DIP_SS_REC_0:      return TUN(EStage_WPEx2_P2_SS_F0);
    case S_WPEX2_PQDIP_SS_REC_0:    return TUN(EStage_WPEx2_P2_PQDIP_SS_F0);
    case S_DIP_REC_5_VLPNR:         return TUN(EStage_P2_MS_F5_VLPNR);
    case S_DIP_REC_4_VLPNR:         return TUN(EStage_P2_MS_F4_VLPNR);
    case S_DIP_REC_3_VLPNR:         return TUN(EStage_P2_MS_F3_VLPNR);
    case S_DIP_REC_2_VLPNR:         return TUN(EStage_P2_MS_F2_VLPNR);
    case S_DIP_REC_1_VLPNR:         return TUN(EStage_P2_MS_F1_VLPNR);
    case S_DIP_REC_1_VLPNR_BOK:     return TUN(EStage_P2_MS_F1_VLPNR_BOK);
    case S_DIP_REC_1_PFT_VLPNR:     return TUN(EStage_P2_MS_F1_PFT_VLPNR);
    case S_DIP_REC_1_AICOLOR_VLPNR: return TUN(EStage_P2_MS_F1_CSMCS_VLPNR);
    case S_DIP_REC_1_AICOLOR_VLPNR_BOK:
                                  return TUN(EStage_P2_MS_F1_VLPNR_CSMCS_BOK);
    case S_DIP_REC_1_PFT_AICOLOR_VLPNR:
                                  return TUN(EStage_P2_MS_F1_PFT_CSMCS_VLPNR);
    case S_DIP_BOK_1_VLPNR_BOK:   return TUN(EStage_P2_MS_B1_VLPNR_BOK);
    case S_DIP_REC_0_VLPNR:       return TUN(EStage_P2_MS_F0_VLPNR);
    case S_DIP_REC_0_VLPNR_BOK:   return TUN(EStage_P2_MS_F0_VLPNR_BOK);
    case S_PQDIP_REC_0_VLPNR:     return TUN(EStage_P2_PQDIP_MS_F0_VLPNR);
    case S_PQDIP_REC_0_VLPNR_BOK: return TUN(EStage_P2_PQDIP_MS_F0_VLPNR_BOK);
    case S_WPE_DIP_REC_0_VLPNR:   return TUN(EStage_WPE_P2_MS_F0_VLPNR);
    case S_WPE_PQDIP_REC_0_VLPNR: return TUN(EStage_WPE_P2_PQDIP_MS_F0_VLPNR);
    case S_PQDIP:             return TUN(EStage_Pure_PQDIP);
    case S_WPE_PQDIP:         return TUN(EStage_WPE_PQDIP);
    case S_DIP_1_LAYER_DEBUG: return INVALID_STAGE;
    case S_WPE_AINR_FRAME:    return TUN(EStage_WPE_AINR_FRAME);
    case S_SW_DATA:           return TUN(EStage_P2S_Default);
    default:                  return INVALID_STAGE;
  }
}
#pragma pop_macro("TUN")

uint8_t ISPStageMappingImpl::mapIsBS(
                            ISPStageMapping::P2Stage p2Stage) const {
  switch (p2Stage) {
    case S_WPE_ME_L0:
    case S_WPE_DS_ME_L0_L1:
    case S_DS_ME_L1:
    case S_DS_PFT_ME_L1:
    case S_DS_HWMVP:
    case S_CONF_DS:
    case S_WPE_DS_CUR_F1:
    case S_DS_CUR_F1:
    case S_DS_CUR_F4:
    case S_WPE_DS_PRE_F1:
    case S_DS_PRE_F4:
    case S_DS_PRE_VBI:
    case S_WPE_WEIGHT:
    case S_WPE_NRX_F1:
    case S_WPE_AISEG:
    case S_DS_MS:
      return 1;
    default:
      return 0;
  }
}

