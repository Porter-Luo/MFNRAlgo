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

#define LOG_TAG "FlashRefine"

/***********************************************************
 * Headers
 **********************************************************/

/* aaa common headers */
#include <flash_utils.h>

/* custom headers */
#include <flash_tuning_custom.h>

/* flash headers */
#include <platform/flash_custom_adapter.h>
#include <flash_duty.h>
#include <flash_mgr_m.h>
#include <platform/flash_platform_adapter.h>
#include <flash_pline.h>

#define PLINE_AFE_GAIN_BASE 1024.0
#define PLINE_ISP_GAIN_BASE 1024.0

/* misc */
#include <math.h>

/***********************************************************
 * Define macros
 **********************************************************/
/* android property */
#define PROP_FLASH_LOW_REF "vendor.flash_low_ref" /* new flow */

bool FlashMgrM::isEisStable() {
  /* not implemented */
  return true;
}

bool FlashMgrM::isAcceGyroStable() {
  /* not implemented */
  return true;
}

bool FlashMgrM::isLowReflectance() {
  int propLowRef = 0;

  propLowRef = PROPERTY_GET(PROP_FLASH_LOW_REF, 0);
  logI("propLowRef = %d, mIsLowRef = %d\n", propLowRef, mIsLowRef);
  return (propLowRef || ((mFacingSensor == 1) &&
                         mSubFlashCustomization));
}

bool FlashMgrM::isLowConfidence() {
  return (!isEisStable()) || (!isAcceGyroStable()) || (isLowReflectance());
}

bool FlashMgrM::isWellControl() {
  logI("i4DeltaBV = %d, bAEStable = %d\n", mDeltaBV,
       mAEStable);
  return (mDeltaBV == 0) && (mAEStable);
}

void FlashMgrM::CalculateEtGainMainFlash() {
  cust_getPanelFlashEnergy(m_i4EngPreflash, m_i4EngMainflash);
  double C1 = static_cast<double>(m_strEtGainNormal.u4Eposuretime) /
              m_strEtGainTorchAE.u4Eposuretime * m_strEtGainNormal.u4AfeGain /
              m_strEtGainTorchAE.u4AfeGain * m_strEtGainNormal.u4IspGain /
              m_strEtGainTorchAE.u4IspGain;
  double C2 = static_cast<double>(m_i4EngMainflash) / m_i4EngPreflash;

  logI("C1/C2=%lf/%lf\n", C1, C2);

  strEvSetting EtGainTemp = m_strEtGainTorchAE;
  if (C1 <= 1.07) {
    logI("C1=%lf\n", C1);
    EtGainTemp.u4Eposuretime /= C2;
  } else {
    logI("C1=%lf\n", C1);
    EtGainTemp.u4Eposuretime *= (C1 / ((C2 * C1) - C2 + 1));
  }
  searchPlineIndex(&EtGainTemp, &m_strEtGainMainFlash, 0);
}

void FlashMgrM::CWVControl() {
  CalculateEtGainMainFlash();
}

void FlashMgrM::EtGainTrans4() {
  CalculateEtGainMainFlash();
  searchPlineIndex(&m_strEtGainMainFlash, &m_strEtGainMainFlash,
                   mDeltaBV);
}

void FlashMgrM::decideMainFlashEng() {
  int dutyIndex = 0;
#if 0
  dutyIndex = FlashCustomAdapter::getInstance(mSensorIdx)->getDecideMfDutyIdx();
  m_i4EngMainflash = FlashCustomAdapter::getInstance(mSensorIdx)
                         ->getYTabByDutyIndex(dutyIndex);
#endif
  mAlgoExpPara.duty = dutyIndex;
  logI("Eng-P/M(%d/%d)\n", m_i4EngPreflash, m_i4EngMainflash);
}

void FlashMgrM::dumpDeciderInfo() {
  logI("[CAT][FLASH] DDD: Eng-P:%d Eng-M:%d\n",
       m_i4EngPreflash, m_i4EngMainflash);
  logI("DDD i4DeltaBV=%d bAEStable=%d\n", mDeltaBV,
       mAEStable);
  logI("DDD normal exp/afe/isp=%d/%d/%d\n", m_strEtGainNormal.u4Eposuretime,
       m_strEtGainNormal.u4AfeGain, m_strEtGainNormal.u4IspGain);
  logI("DDD torch  exp/afe/isp=%d/%d/%d\n", m_strEtGainTorchAE.u4Eposuretime,
       m_strEtGainTorchAE.u4AfeGain, m_strEtGainTorchAE.u4IspGain);
  logI("DDD main   exp/afe/isp=%d/%d/%d\n", m_strEtGainMainFlash.u4Eposuretime,
       m_strEtGainMainFlash.u4AfeGain, m_strEtGainMainFlash.u4IspGain);
}

void FlashMgrM::searchPlineIndex(strEvSetting* a_rEvSettingInput,
                                 strEvSetting* a_rEvSettingOutput,
                                 int i4DeltaBV) {
  int exp;
  int afe;
  int isp;
  exp = a_rEvSettingInput->u4Eposuretime;
  afe = a_rEvSettingInput->u4AfeGain;
  isp = a_rEvSettingInput->u4IspGain;
  logI("input exp/afe/isp=%d/%d/%d\n", exp, afe, isp);
  if (i4DeltaBV != 0) {
    logI("i4DeltaBV=%d exp=%d\n", i4DeltaBV, exp);
    exp = exp * pow(2, static_cast<double>(i4DeltaBV) / 10);
    logI("exp_new=%d\n", exp);
  }
  int bestInd = 0;
  int ispBase = FlashPlatformAdapter::getInstance(mSensorIdx)->getIspGainBase();
  int err;
  err = FlashPlineTool::searchAePlineIndex(&bestInd, &mCapAEPlineTable, exp,
                                           afe, isp);
  if (err != 0 || mCapAEPlineTable.pCurrentTable == NULL) {
    logE("searchAePlineIndex err");
    return;
  }
  exp = a_rEvSettingOutput->u4Eposuretime =
      mCapAEPlineTable.pCurrentTable->sPlineTable[bestInd].u4Eposuretime;
  afe = a_rEvSettingOutput->u4AfeGain =
      mCapAEPlineTable.pCurrentTable->sPlineTable[bestInd].u4AfeGain;
  isp = a_rEvSettingOutput->u4IspGain =
      mCapAEPlineTable.pCurrentTable->sPlineTable[bestInd].u4IspGain * ispBase /
      PLINE_ISP_GAIN_BASE;
  logI("output exp/afe/isp=%d/%d/%d\n", exp, afe, isp);
  return;
}

int FlashMgrM::setSubFlashCustomization(int en) {
  logI("setSubFlashCustomization(): enable(%d).", en);
  mSubFlashCustomization = en;
  return 0;
}

int FlashMgrM::getSubFlashCustomization() {
  return mSubFlashCustomization;
}
