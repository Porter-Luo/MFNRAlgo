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
 * MediaTek Inc. (C) 2022. All rights reserved.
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

#include <p2g/pathEngine/PathEngine_type.h>

#ifdef _LOCAL_HOST_UT_
// #include "test/UT_LogUtil.h"
#else  // _LOCAL_HOST_UT_
#include "../DebugControl.h"
#define PIPE_CLASS_TAG "HwSelector"
#define PIPE_TRACE TRACE_P2G_HW_SELECTOR
#include "fpipe/PipeLog.h"
CAM_ULOG_DECLARE_MODULE_ID(MOD_P2G_P2GMGR);
#endif  // _LOCAL_HOST_UT_

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {
namespace P2G {

HwSelector::HwSelector() {}

HwSelector::~HwSelector() {}

void HwSelector::init(const Config& cfg) {
  mCfg = cfg;
}

WPEInfo::WPE_HW HwSelector::getHwTypeWPE(PEU_Stage stage,
                                         const WPEParam& param) const {
  WPEInfo::WPE_HW retHwType = WPEInfo::WPE_INVALID;
  switch (mCfg.mPlatInfo.mHwIspVer) {
    case MCNR::ISPVer::ISP71:
      retHwType = getHwTypeWPE_71(stage, param);
      break;
    case MCNR::ISPVer::ISP7S:
      retHwType = getHwTypeWPE_7S(stage, param);
      break;
    case MCNR::ISPVer::ISP7SP:
      retHwType = mCfg.mPlatInfo.mHasHWMEL1 ?
        getHwTypeWPE_7SP(stage, param) : getHwTypeWPE_7SP_L(stage, param);
      break;
    default:
      MY_LOGF("Stage(%s) IspVer %u not support, need check",
              toName(stage), mCfg.mPlatInfo.mHwIspVer);
  }
  MY_LOGF_IF(retHwType == WPEInfo::WPE_INVALID,
             "Stage(%s) WPE HwType is WPE_INVALID", toName(stage));
  return retHwType;
}

// need check
WPEInfo::WPE_HW HwSelector::getHwTypeWPE_71(PEU_Stage stage,
                                            const WPEParam& param) const {
#pragma push_macro("R_PIPEA")
#pragma push_macro("R_PIPEB")
#pragma push_macro("R_EIS")
#pragma push_macro("CASE_SWHW")
#define R_PIPEA (mCfg.mPlatInfo.mHasLWPE ? WPEInfo::WPE_LITE :\
                                           WPEInfo::WPE_EIS)
#define R_PIPEB (WPEInfo::WPE_TNR)
#define R_EIS (WPEInfo::WPE_EIS)
#define CASE_SWHW(stage) case SW_##stage:\
                         case HW_##stage

  switch (stage) {
    CASE_SWHW(WPE_DS_ME_L0):
    CASE_SWHW(WPE_ME_L0):
    CASE_SWHW(WPE_DS_ME_L0_L1):
    CASE_SWHW(WPE_DS_CUR_F1):
    CASE_SWHW(DS_PRE_F1):
    case HW_WPE_W_F5:
    case HW_WPE_W_F4:
    case HW_WPE_W_F3:
    case HW_WPE_W_F2:
    case HW_WPE_W_F1:
      return R_PIPEA;
    case SW_WPE_W:
      if (param.mSubStage == SUB_STAGE::SW_WPE_W1) return R_PIPEA;
      if (param.mSubStage == SUB_STAGE::SW_WPE_W0) return R_PIPEB;
      else
        return WPEInfo::WPE_INVALID;
    case HW_WPE_W_F0:
    CASE_SWHW(WPE_DIP_F0):
    CASE_SWHW(WPE_PQDIP_F0):
    CASE_SWHW(WPE_PQDIP):
      return R_PIPEB;
    CASE_SWHW(WPEX2_DIP_F0):
    CASE_SWHW(WPEX2_PQDIP_F0):
      if (param.mType == WPEInfo::WPE_WARPMAP)    return R_EIS;
      if (param.mType == WPEInfo::WPE_MOTIONMAP)  return R_PIPEB;
      else
        return WPEInfo::WPE_INVALID;
    default:
      return WPEInfo::WPE_INVALID;
  }
#pragma pop_macro("R_PIPEA")
#pragma pop_macro("R_PIPEB")
#pragma pop_macro("R_EIS")
#pragma pop_macro("CASE_SWHW")
}

// need check
WPEInfo::WPE_HW HwSelector::getHwTypeWPE_7S(PEU_Stage stage,
                                            const WPEParam& param) const {
#pragma push_macro("R_PIPEA")
#pragma push_macro("R_PIPEB")
#pragma push_macro("R_EIS")
#pragma push_macro("CASE_SWHW")
#define R_PIPEA (mCfg.mPlatInfo.mHasLWPE ? WPEInfo::WPE_LITE :\
                                           WPEInfo::WPE_EIS)
#define R_PIPEB (WPEInfo::WPE_TNR)
#define R_EIS (WPEInfo::WPE_EIS)
#define CASE_SWHW(stage) case SW_##stage:\
                         case HW_##stage

  switch (stage) {
    CASE_SWHW(WPE_DS_ME_L0):
    CASE_SWHW(WPE_ME_L0):
    CASE_SWHW(WPE_DS_ME_L0_L1):
    CASE_SWHW(WPE_AISEG):
    CASE_SWHW(WPE_DS_CUR_F1):
    CASE_SWHW(DS_PRE_F1):
    case HW_WPE_W_F5:
    case HW_WPE_W_F4:
    case HW_WPE_W_F3:
    case HW_WPE_W_F2:
    case HW_WPE_W_F1:
    case HW_WPE_NRX_F1:
      return R_PIPEA;
    case SW_WPE_W:
      if (param.mSubStage == SUB_STAGE::SW_WPE_W1) return R_PIPEA;
      if (param.mSubStage == SUB_STAGE::SW_WPE_W0) return R_PIPEB;
      else
        return WPEInfo::WPE_INVALID;
    case HW_WPE_W_F0:
    CASE_SWHW(WPE_DIP_F0):
    CASE_SWHW(WPE_PQDIP_F0):
    CASE_SWHW(WPE_DIP_SS_F0):
    CASE_SWHW(WPE_PQDIP_SS_F0):
    CASE_SWHW(WPE_PQDIP):
      return R_PIPEB;
    CASE_SWHW(WPE_DIP_F0_VLPNR):
    CASE_SWHW(WPE_PQDIP_F0_VLPNR):
      return R_EIS;
    CASE_SWHW(WPEX2_DIP_F0):
    CASE_SWHW(WPEX2_PQDIP_F0):
    CASE_SWHW(WPEX2_DIP_SS_F0):
    CASE_SWHW(WPEX2_PQDIP_SS_F0):
      if (param.mType == WPEInfo::WPE_WARPMAP)    return R_EIS;
      if (param.mType == WPEInfo::WPE_MOTIONMAP)  return R_PIPEB;
      else
        return WPEInfo::WPE_INVALID;
    default:
      return WPEInfo::WPE_INVALID;
  }
#pragma pop_macro("R_PIPEA")
#pragma pop_macro("R_PIPEB")
#pragma pop_macro("R_EIS")
#pragma pop_macro("CASE_SWHW")
}

WPEInfo::WPE_HW HwSelector::getHwTypeWPE_7SP(PEU_Stage stage,
                                             const WPEParam& param) const {
#pragma push_macro("R_PIPEA")
#pragma push_macro("R_PIPEB")
#pragma push_macro("R_EIS")
#pragma push_macro("CASE_SWHW")
#define R_PIPEA (mCfg.mPlatInfo.mHasLWPE ? WPEInfo::WPE_LITE :\
                                           WPEInfo::WPE_EIS)
#define R_PIPEB (WPEInfo::WPE_TNR)
#define R_EIS (WPEInfo::WPE_EIS)
#define CASE_SWHW(stage) case SW_##stage:\
                         case HW_##stage

  switch (stage) {
    CASE_SWHW(WPE_DS_ME_L0):
    CASE_SWHW(WPE_ME_L0):
    CASE_SWHW(WPE_DS_ME_L0_L1):
    CASE_SWHW(WPE_AISEG):
    CASE_SWHW(WPE_DS_CUR_F1):
    CASE_SWHW(DS_PRE_F1):
    case HW_WPE_W_F5:
    case HW_WPE_W_F4:
    case HW_WPE_W_F3:
    case HW_WPE_W_F2:
    case HW_WPE_W_F1:
    case HW_WPE_NRX_F1:
      return R_PIPEA;
    case SW_WPE_W:
      if (param.mSubStage == SUB_STAGE::SW_WPE_W1) return R_PIPEA;
      if (param.mSubStage == SUB_STAGE::SW_WPE_W0) return R_PIPEB;
      else
        return WPEInfo::WPE_INVALID;
    case HW_WPE_W_F0:
    CASE_SWHW(WPE_DIP_F0):
    CASE_SWHW(WPE_DIP_F0_BOK):
    CASE_SWHW(WPE_PQDIP_F0):
    CASE_SWHW(WPE_PQDIP_F0_BOK):
    CASE_SWHW(WPE_DIP_SS_F0):
    CASE_SWHW(WPE_PQDIP_SS_F0):
    CASE_SWHW(WPE_PQDIP):
      return R_PIPEB;
    CASE_SWHW(WPE_DIP_F0_VLPNR):
    CASE_SWHW(WPE_PQDIP_F0_VLPNR):
      return R_EIS;
    CASE_SWHW(WPEX2_DIP_F0):
    CASE_SWHW(WPEX2_PQDIP_F0):
    CASE_SWHW(WPEX2_DIP_SS_F0):
    CASE_SWHW(WPEX2_PQDIP_SS_F0):
      if (param.mType == WPEInfo::WPE_WARPMAP)    return R_EIS;
      if (param.mType == WPEInfo::WPE_MOTIONMAP)  return R_PIPEB;
      else
        return WPEInfo::WPE_INVALID;
    default:
      return WPEInfo::WPE_INVALID;
  }
#pragma pop_macro("R_PIPEA")
#pragma pop_macro("R_PIPEB")
#pragma pop_macro("R_EIS")
#pragma pop_macro("CASE_SWHW")
}

WPEInfo::WPE_HW HwSelector::getHwTypeWPE_7SP_L(PEU_Stage stage,
                                               const WPEParam& param) const {
#pragma push_macro("R_PIPEB")
#pragma push_macro("R_EIS")
#pragma push_macro("CASE_SWHW")
#define R_PIPEB (WPEInfo::WPE_TNR)
#define R_EIS (WPEInfo::WPE_EIS)
#define CASE_SWHW(stage) case SW_##stage:\
                         case HW_##stage

  switch (stage) {
    CASE_SWHW(WPE_DS_ME_L0):
    CASE_SWHW(WPE_ME_L0):
    CASE_SWHW(WPE_DS_ME_L0_L1):
    CASE_SWHW(WPE_AISEG):
    CASE_SWHW(WPE_DS_CUR_F1):
    CASE_SWHW(DS_PRE_F1):
    case HW_WPE_W_F5:
    case HW_WPE_W_F4:
    case HW_WPE_W_F3:
    case HW_WPE_W_F2:
    case HW_WPE_W_F1:
    case HW_WPE_NRX_F1:
      return R_PIPEB;
    case SW_WPE_W:
      if (param.mSubStage == SUB_STAGE::SW_WPE_W1) return R_PIPEB;
      if (param.mSubStage == SUB_STAGE::SW_WPE_W0) return R_PIPEB;
      else
        return WPEInfo::WPE_INVALID;
    case HW_WPE_W_F0:
    CASE_SWHW(WPE_DIP_F0):
    CASE_SWHW(WPE_DIP_F0_BOK):
    CASE_SWHW(WPE_PQDIP_F0):
    CASE_SWHW(WPE_PQDIP_F0_BOK):
    CASE_SWHW(WPE_DIP_SS_F0):
    CASE_SWHW(WPE_PQDIP_SS_F0):
    CASE_SWHW(WPE_PQDIP):
      return R_PIPEB;
    CASE_SWHW(WPE_DIP_F0_VLPNR):
    CASE_SWHW(WPE_PQDIP_F0_VLPNR):
      return R_EIS;
    CASE_SWHW(WPEX2_DIP_F0):
    CASE_SWHW(WPEX2_PQDIP_F0):
    CASE_SWHW(WPEX2_DIP_SS_F0):
    CASE_SWHW(WPEX2_PQDIP_SS_F0):
      if (param.mType == WPEInfo::WPE_WARPMAP)    return R_EIS;
      if (param.mType == WPEInfo::WPE_MOTIONMAP)  return R_PIPEB;
      else
        return WPEInfo::WPE_INVALID;
    default:
      return WPEInfo::WPE_INVALID;
  }
#pragma pop_macro("R_PIPEB")
#pragma pop_macro("R_EIS")
#pragma pop_macro("CASE_SWHW")
}

MCNR::TRType HwSelector::getHwTypeTRAW(PEU_Stage stage,
                                       const TRAWParam& param) const {
  MCNR::TRType retHwType = MCNR::TRType::UNKNOWN;
  switch (mCfg.mPlatInfo.mHwIspVer) {
    case MCNR::ISPVer::ISP71:
      retHwType = getHwTypeTRAW_71(stage, param);
      break;
    case MCNR::ISPVer::ISP7S:
      retHwType = getHwTypeTRAW_7S(stage, param);
      break;
    case MCNR::ISPVer::ISP7SP:
      retHwType = mCfg.mPlatInfo.mHasHWMEL1 ?
        getHwTypeTRAW_7SP(stage, param) : getHwTypeTRAW_7SP_L(stage, param);
      break;
    default:
      MY_LOGF("Stage(%s) IspVer %u not support, need check",
              toName(stage), mCfg.mPlatInfo.mHwIspVer);
  }
  MY_LOGF_IF(retHwType == MCNR::TRType::UNKNOWN,
             "Stage(%s) TRAW HwType is UNKNOWN", toName(stage));
  return retHwType;
}

MCNR::TRType HwSelector::getHwTypeTRAW_71(PEU_Stage stage,
                                          const TRAWParam& param) const {
  (void)param;
#pragma push_macro("CASE_SWHW")
#pragma push_macro("R_XTR")
#pragma push_macro("R_LTR")
#pragma push_macro("R_TR")
#define CASE_SWHW(stage) case SW_##stage:\
                         case HW_##stage
#define R_XTR (mCfg.mPlatInfo.mHasXTRAW ? MCNR::TRType::XTR :\
                                          MCNR::TRType::TR)
#define R_LTR (MCNR::TRType::LTR)
#define R_TR (MCNR::TRType::TR)

  switch (stage) {
    CASE_SWHW(DS_3rd):
    CASE_SWHW(DS_3rd_RAW):
    CASE_SWHW(DS_F1_IN):
    CASE_SWHW(DS_ME_L0):
    CASE_SWHW(WPE_DS_ME_L0):
      return R_XTR;
    CASE_SWHW(WPE_DS_ME_L0_L1):
    CASE_SWHW(DS_ME_L1):
      return R_LTR;
    CASE_SWHW(DS_HWMVP):
      return R_TR;
    CASE_SWHW(DS_CUR_F0):
    CASE_SWHW(WPE_DS_CUR_F1):
    CASE_SWHW(DS_CUR_F1):
    CASE_SWHW(DS_CUR_F4):
      return R_TR;
    CASE_SWHW(DS_PRE_F1):
    CASE_SWHW(DS_PRE_F4):
    CASE_SWHW(DS_PRE_VBI):
      return R_LTR;
    CASE_SWHW(DS_CONF5):
    CASE_SWHW(DS_CONF4):
    CASE_SWHW(DS_CONF3):
    CASE_SWHW(DS_CONF2):
    CASE_SWHW(DS_CONF1):
    CASE_SWHW(DS_CONF0):
      return R_TR;
    default:
      return MCNR::TRType::UNKNOWN;
  }
#pragma pop_macro("CASE_SWHW")
#pragma pop_macro("R_XTR")
#pragma pop_macro("R_LTR")
#pragma pop_macro("R_TR")
}

MCNR::TRType HwSelector::getHwTypeTRAW_7S(PEU_Stage stage,
                                          const TRAWParam& param) const {
#pragma push_macro("CASE_SWHW")
#pragma push_macro("R_PIPEX")
#pragma push_macro("R_PIPEA")
#pragma push_macro("R_PIPEB")
#pragma push_macro("R_CUR_DS")

#define CASE_SWHW(stage) case SW_##stage:\
                         case HW_##stage
#define R_PIPEX (ufoIn     ? MCNR::TRType::TR :\
                             MCNR::TRType::LTR)
#define R_PIPEA (canUseLtr ? MCNR::TRType::LTR :\
                             MCNR::TRType::TR)
#define R_PIPEB (canUseLtr ? MCNR::TRType::LTR :\
                             MCNR::TRType::TR);
#define R_CUR_DS ((canUseTr) ? MCNR::TRType::TR :\
                               MCNR::TRType::LTR)
    bool ufoIn = param.mUfoIn;
    bool LtrOccupied = mCfg.mApuDirectCoupleUseLtr ||
                       mCfg.mPreProcUseLtr ||
                       (mCfg.mInMode == MCNR::InMode::F0);
    bool canUseLtr = !LtrOccupied && !ufoIn;
    bool canUseTr = param.mNeedTncs;

    switch (stage) {
      CASE_SWHW(DS_3rd):
      CASE_SWHW(DS_3rd_RAW):
      CASE_SWHW(DS_F1_IN):
        return R_PIPEX;
      CASE_SWHW(DS_ME_L0):
      CASE_SWHW(WPE_DS_ME_L0):
      CASE_SWHW(WPE_DS_ME_L0_L1):
      CASE_SWHW(DS_ME_L1):
      CASE_SWHW(DS_PFT_ME_L1):
        return R_PIPEA;
      CASE_SWHW(DS_CUR_F0):
      CASE_SWHW(WPE_DS_CUR_F1):
      CASE_SWHW(DS_CUR_F1):
      CASE_SWHW(DS_CUR_F4):
        return R_CUR_DS;
      CASE_SWHW(DS_HWMVP):
      CASE_SWHW(DS_PRE_F1):
      CASE_SWHW(DS_PRE_F4):
      CASE_SWHW(DS_PRE_VBI):
      CASE_SWHW(DS_CONF5):
      CASE_SWHW(DS_CONF4):
      CASE_SWHW(DS_CONF3):
      CASE_SWHW(DS_CONF2):
      CASE_SWHW(DS_CONF1):
      CASE_SWHW(DS_CONF0):
        return R_PIPEB;
      default:
        return MCNR::TRType::UNKNOWN;
    }
#pragma pop_macro("CASE_SWHW")
#pragma pop_macro("R_PIPEX")
#pragma pop_macro("R_PIPEA")
#pragma pop_macro("R_PIPEB")
#pragma pop_macro("R_CUR_DS")
}

MCNR::TRType HwSelector::getHwTypeTRAW_7SP(PEU_Stage stage,
                                           const TRAWParam& param) const {
#pragma push_macro("CASE_SWHW")
#pragma push_macro("R_PIPEX")
#pragma push_macro("R_PIPEA")
#pragma push_macro("R_PIPEB")
#pragma push_macro("R_CUR_DS")

#define CASE_SWHW(stage) case SW_##stage:\
                         case HW_##stage
#define R_PIPEX (ufoIn     ? MCNR::TRType::TR :\
                             MCNR::TRType::LTR)
#define R_PIPEA (canUseLtr ? MCNR::TRType::LTR :\
                             MCNR::TRType::TR)
#define R_PIPEB (canUseLtr ? MCNR::TRType::LTR :\
                             MCNR::TRType::TR);
    bool ufoIn = param.mUfoIn;
    bool LtrOccupied = mCfg.mApuDirectCoupleUseLtr ||
                       mCfg.mPreProcUseLtr ||
                       (mCfg.mInMode == MCNR::InMode::F0);
    bool canUseLtr = !LtrOccupied && !ufoIn;

    switch (stage) {
      CASE_SWHW(DS_3rd):
      CASE_SWHW(DS_3rd_RAW):
      CASE_SWHW(DS_F1_IN):
        return R_PIPEX;
      CASE_SWHW(DS_ME_L0):
      CASE_SWHW(WPE_DS_ME_L0):
      CASE_SWHW(WPE_DS_ME_L0_L1):
      CASE_SWHW(DS_ME_L1):
      CASE_SWHW(DS_PFT_ME_L1):
        return R_PIPEA;
      CASE_SWHW(DS_CUR_F0):
      CASE_SWHW(WPE_DS_CUR_F1):
      CASE_SWHW(DS_CUR_F1):
      CASE_SWHW(DS_CUR_F4):
        return R_PIPEA;
      CASE_SWHW(DS_HWMVP):
      CASE_SWHW(DS_PRE_F1):
      CASE_SWHW(DS_PRE_F4):
      CASE_SWHW(DS_PRE_VBI):
      CASE_SWHW(DS_CONF5):
      CASE_SWHW(DS_CONF4):
      CASE_SWHW(DS_CONF3):
      CASE_SWHW(DS_CONF2):
      CASE_SWHW(DS_CONF1):
      CASE_SWHW(DS_CONF0):
        return R_PIPEB;
      default:
        return MCNR::TRType::UNKNOWN;
    }
#pragma pop_macro("CASE_SWHW")
#pragma pop_macro("R_PIPEX")
#pragma pop_macro("R_PIPEA")
#pragma pop_macro("R_PIPEB")
#pragma pop_macro("R_CUR_DS")
}

MCNR::TRType HwSelector::getHwTypeTRAW_7SP_L(PEU_Stage stage,
                                             const TRAWParam& param) const {
#pragma push_macro("CASE_SWHW")
#pragma push_macro("R_PIPEX")
#pragma push_macro("R_PIPEB")
#pragma push_macro("R_CUR_DS")

#define CASE_SWHW(stage) case SW_##stage:\
                         case HW_##stage
#define R_PIPEX (ufoIn     ? MCNR::TRType::TR :\
                             MCNR::TRType::LTR)
#define R_PIPEB (canUseLtr ? MCNR::TRType::LTR :\
                             MCNR::TRType::TR);
    bool ufoIn = param.mUfoIn;
    bool LtrOccupied = mCfg.mApuDirectCoupleUseLtr ||
                       mCfg.mPreProcUseLtr ||
                       (mCfg.mInMode == MCNR::InMode::F0);
    bool canUseLtr = !LtrOccupied && !ufoIn;

    switch (stage) {
      CASE_SWHW(DS_3rd):
      CASE_SWHW(DS_3rd_RAW):
      CASE_SWHW(DS_F1_IN):
        return R_PIPEX;
      CASE_SWHW(DS_ME_L0):
      CASE_SWHW(WPE_DS_ME_L0):
      CASE_SWHW(WPE_DS_ME_L0_L1):
      CASE_SWHW(DS_ME_L1):
      CASE_SWHW(DS_PFT_ME_L1):
        return R_PIPEB;
      CASE_SWHW(DS_CUR_F0):
      CASE_SWHW(WPE_DS_CUR_F1):
      CASE_SWHW(DS_CUR_F1):
      CASE_SWHW(DS_CUR_F4):
        return R_PIPEB;
      CASE_SWHW(DS_HWMVP):
      CASE_SWHW(DS_PRE_F1):
      CASE_SWHW(DS_PRE_F4):
      CASE_SWHW(DS_PRE_VBI):
      CASE_SWHW(DS_CONF5):
      CASE_SWHW(DS_CONF4):
      CASE_SWHW(DS_CONF3):
      CASE_SWHW(DS_CONF2):
      CASE_SWHW(DS_CONF1):
      CASE_SWHW(DS_CONF0):
        return R_PIPEB;
      default:
        return MCNR::TRType::UNKNOWN;
    }
#pragma pop_macro("CASE_SWHW")
#pragma pop_macro("R_PIPEX")
#pragma pop_macro("R_PIPEB")
#pragma pop_macro("R_CUR_DS")
}

}  // namespace P2G
}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam

