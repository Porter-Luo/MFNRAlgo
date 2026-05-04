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

#define PIPE_CLASS_TAG "PortSelector"
#define PIPE_TRACE TRACE_P2G_PORT_SELECTOR
#include "fpipe/PipeLog.h"
CAM_ULOG_DECLARE_MODULE_ID(MOD_P2G_P2GMGR);

namespace NSCam {
namespace NSCamFeature {
namespace NSFeaturePipe {
namespace P2G {

void PortSelector::init(const Config& cfg) {
  mConfig = cfg;
}

void PortSelector::fillME_HW(PEU& peu, const ME_T& me) const {
  if (mConfig.mIspVer >= MCNR::ISPVer::ISP7S) {
    fillME_HW_7S(peu, me);
  } else {
    MY_LOGF("IspVer %s not support, need check", MCNR::toName(mConfig.mIspVer));
  }
}

static bool assign(BPDstImg& peuPort, const BPSrcImg& port) {
  if (port) peuPort = port;
  return (port);
}

#pragma push_macro("ASSIGN")
#define ASSIGN(peuPort, port) \
  MY_LOGE_IF(!assign(peuPort, port), \
    "Error: port "#port" must be filled for %s", \
    MCNR::toName(mConfig.mIspVer))

void PortSelector::fillME_HW_7S(PEU& peu, const ME_T& me) const {
  switch (peu.mStage) {
  case HW_ME_3PASS_MODE_0:
    fillME_HW_7S_M0(peu, me);
    break;
  case HW_ME_3PASS_MODE_1:
    fillME_HW_7S_M1(peu, me);
    break;
  case HW_ME_1PASS:
  case HW_ME_BATCH:
    fillME_HW_7S_M2(peu, me);
    break;
  case HW_ME_1PASS_MODE_3:
  case HW_ME_BATCH_MODE_3:
    fillME_HW_7S_M3(peu, me);
    break;
  default:
      MY_LOGE("Invalid peu stage %u not support, need check", peu.mStage);
  }
}

void PortSelector::fillME_HW_7S_M0(PEU& peu, const ME_T& me) const {
  // input
  ASSIGN(peu.mHWIn.mTuning,     me.mTuningA);
  ASSIGN(peu.mHWIn.mME_C0,      me.mC0);
  peu.mHWIn.mME_C1 = me.mC1;
  ASSIGN(peu.mHWIn.mME_P0,      me.mP0);
  peu.mHWIn.mME_P1 = me.mP1;
  ASSIGN(peu.mHWIn.mME_B_MV0_P, me.mMV0PI);
  ASSIGN(peu.mHWIn.mME_A_MV1_P, me.mMV1PI);

  // output
  ASSIGN(peu.mHWOut.mME_CONFO,  me.mCONFO);
  ASSIGN(peu.mHWOut.mME_FST,    me.mFSTO);
  ASSIGN(peu.mHWOut.mME_MV0O,   me.mMV0O);
  ASSIGN(peu.mHWOut.mME_MV1O,   me.mMV1O);
  ASSIGN(peu.mHWOut.mME_FMB0,   me.mFMB0O);
  ASSIGN(peu.mHWOut.mME_FMB1,   me.mFMB1O);
}

void PortSelector::fillME_HW_7S_M1(PEU& peu, const ME_T& me) const {
  // input
  ASSIGN(peu.mHWIn.mTuning,     me.mTuningA);
  ASSIGN(peu.mHWIn.mME_C0,      me.mC0);
  peu.mHWIn.mME_C1 = me.mC1;
  ASSIGN(peu.mHWIn.mME_P0,      me.mP0);
  peu.mHWIn.mME_P1 = me.mP1;
  ASSIGN(peu.mHWIn.mME_MIL,     me.mMM_MILI);
  ASSIGN(peu.mHWIn.mME_A_FST,   me.mFSTI);
  ASSIGN(peu.mHWIn.mMM_FST,     me.mMM_FSTI);
  ASSIGN(peu.mHWIn.mME_A_MV0,   me.mMV0I);
  ASSIGN(peu.mHWIn.mME_A_FMB1,  me.mFMB1I);

  // output
  ASSIGN(peu.mHWOut.mME_CONFO,  me.mCONFO);
  ASSIGN(peu.mHWOut.mME_MMAPO,  me.mMMAPO);
  ASSIGN(peu.mHWOut.mME_FST,    me.mFSTO);
  ASSIGN(peu.mHWOut.mME_MV0O,   me.mMV0O);
  ASSIGN(peu.mHWOut.mME_FMB0,   me.mFMB0O);
}

void PortSelector::fillME_HW_7S_M2(PEU& peu, const ME_T& me) const {
  // input
  ASSIGN(peu.mHWIn.mTuning,     me.mTuningA);
  ASSIGN(peu.mHWIn.mME_C0,      me.mC0);
  peu.mHWIn.mME_C1 = me.mC1;
  ASSIGN(peu.mHWIn.mME_P0,      me.mP0);
  peu.mHWIn.mME_P1 = me.mP1;
  ASSIGN(peu.mHWIn.mME_A_MV0_P, me.mMV0PI);
  ASSIGN(peu.mHWIn.mME_A_MV1_P, me.mMV1PI);

  // output
  ASSIGN(peu.mHWOut.mME_CONFO,  me.mCONFO);
  ASSIGN(peu.mHWOut.mME_MMAPO,  me.mMMAPO);
  ASSIGN(peu.mHWOut.mME_FST,    me.mFSTO);
  ASSIGN(peu.mHWOut.mME_MV0O,   me.mMV0O);
  ASSIGN(peu.mHWOut.mME_MV1O,   me.mMV1O);
  ASSIGN(peu.mHWOut.mME_FMB0,   me.mFMB0O);
  ASSIGN(peu.mHWOut.mME_FMB1,   me.mFMB1O);
}

void PortSelector::fillME_HW_7S_M3(PEU& peu, const ME_T& me) const {
  // input
  ASSIGN(peu.mHWIn.mTuning,     me.mTuningA);
  ASSIGN(peu.mHWIn.mME_C0,      me.mC0);
  peu.mHWIn.mME_C1 = me.mC1;
  ASSIGN(peu.mHWIn.mME_P0,      me.mP0);
  peu.mHWIn.mME_P1 = me.mP1;
  ASSIGN(peu.mHWIn.mME_A_MV0_P, me.mMV0PI);
  ASSIGN(peu.mHWIn.mME_A_MV1_P, me.mMV1PI);

  // output
  ASSIGN(peu.mHWOut.mME_CONFO,  me.mCONFO);
  ASSIGN(peu.mHWOut.mME_MMAPO,  me.mMMAPO);
  ASSIGN(peu.mHWOut.mME_FST,    me.mFSTO);
  ASSIGN(peu.mHWOut.mME_MV0O,   me.mMV0O);
  ASSIGN(peu.mHWOut.mME_MV1O,   me.mMV1O);
  ASSIGN(peu.mHWOut.mME_FMB0,   me.mFMB0O);
  ASSIGN(peu.mHWOut.mME_FMB1,   me.mFMB1O);
}

#pragma pop_macro("ASSIGN")

}  // namespace P2G
}  // namespace NSFeaturePipe
}  // namespace NSCamFeature
}  // namespace NSCam
