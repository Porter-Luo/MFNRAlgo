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

/********************************************************************************************
 *     LEGAL DISCLAIMER
 *
 *     (Header of MediaTek Software/Firmware Release or Documentation)
 *
 *     BY OPENING OR USING THIS FILE, BUYER HEREBY UNEQUIVOCALLY ACKNOWLEDGES
AND AGREES
 *     THAT THE SOFTWARE/FIRMWARE AND ITS DOCUMENTATIONS ("MEDIATEK SOFTWARE")
RECEIVED
 *     FROM MEDIATEK AND/OR ITS REPRESENTATIVES ARE PROVIDED TO BUYER ON AN
"AS-IS" BASIS
 *     ONLY. MEDIATEK EXPRESSLY DISCLAIMS ANY AND ALL WARRANTIES, EXPRESS OR
IMPLIED,
 *     INCLUDING BUT NOT LIMITED TO THE IMPLIED WARRANTIES OF MERCHANTABILITY,
FITNESS FOR
 *     A PARTICULAR PURPOSE OR NONINFRINGEMENT. NEITHER DOES MEDIATEK PROVIDE
ANY WARRANTY
 *     WHATSOEVER WITH RESPECT TO THE SOFTWARE OF ANY THIRD PARTY WHICH MAY BE
USED BY,
 *     INCORPORATED IN, OR SUPPLIED WITH THE MEDIATEK SOFTWARE, AND BUYER AGREES
TO LOOK
 *     ONLY TO SUCH THIRD PARTY FOR ANY WARRANTY CLAIM RELATING THERETO.
MEDIATEK SHALL ALSO
 *     NOT BE RESPONSIBLE FOR ANY MEDIATEK SOFTWARE RELEASES MADE TO BUYER'S
SPECIFICATION
 *     OR TO CONFORM TO A PARTICULAR STANDARD OR OPEN FORUM.
 *
 *     BUYER'S SOLE AND EXCLUSIVE REMEDY AND MEDIATEK'S ENTIRE AND CUMULATIVE
LIABILITY WITH
 *     RESPECT TO THE MEDIATEK SOFTWARE RELEASED HEREUNDER WILL BE, AT
MEDIATEK'S OPTION, TO REVISE OR REPLACE THE MEDIATEK SOFTWARE AT ISSUE, OR
REFUND ANY SOFTWARE LICENSE
 *     FEES OR SERVICE CHARGE PAID BY BUYER TO MEDIATEK FOR SUCH MEDIATEK
SOFTWARE AT ISSUE.
 *
 *     THE TRANSACTION CONTEMPLATED HEREUNDER SHALL BE CONSTRUED IN ACCORDANCE
WITH THE LAWS
 *     OF THE STATE OF CALIFORNIA, USA, EXCLUDING ITS CONFLICT OF LAWS
PRINCIPLES.
 ************************************************************************************************/
#define LOG_TAG "awb_cct_feature_v4l2"

#ifndef ENABLE_MY_LOG
#define ENABLE_MY_LOG (1)
#endif

#include <mtkcam-interfaces/utils/std/ULog.h>
#include <awb_custom_types.h>
#include <awb_error_code.h>
#include <camera_custom_awb_nvram.h>
#include <awb_feature.h>
#include <awb_param.h>
#include <include/awb_mgr_if.h>
#include <awb_mgr.h>


// using namespace NS3Av3;
// using namespace NSIspTuning;
// using namespace NSIspTuningv3;

CAM_ULOG_DECLARE_MODULE_ID(MOD_AWB_BASIC);
#define AWB_CCT_LOG(fmt, arg...) CAM_ULOGMD(fmt, ##arg)

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
MRESULT
AwbMgr::CCTOPAWBEnable() {
  MBOOL ret = MFALSE;
  AWB_CCT_LOG("[ACDK_CCT_V2_OP_AWB_ENABLE_AUTO_RUN]\n");

  ret = enableAWB();

  return MTRUE;
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
MRESULT
AwbMgr::CCTOPAWBDisable() {
  MBOOL ret = MFALSE;
  AWB_CCT_LOG("[ACDK_CCT_V2_OP_AWB_DISABLE_AUTO_RUN]\n");

  ret = disableAWB();

  return MTRUE;
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
MRESULT
AwbMgr::CCTOPAWBGetEnableInfo(MINT32* a_pEnableAWB, MUINT32* a_pOutLen) {
  AWB_CCT_LOG("[ACDK_CCT_V2_OP_AWB_GET_AUTO_RUN_INFO]\n");

  *a_pEnableAWB = isAWBEnable();

  *a_pOutLen = sizeof(MINT32);

  AWB_CCT_LOG("AWB Enable = %d\n", *a_pEnableAWB);

  return MTRUE;
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
MRESULT
AwbMgr::CCTOPAWBGetAWBGain(MVOID* a_pAWBGain, MUINT32* a_pOutLen) {
  // AWB_GAIN_T* pAWBGain = (AWB_GAIN_T*)a_pAWBGain;
  AWB_GAIN_T* pAWBGain = reinterpret_cast<AWB_GAIN_T*>(a_pAWBGain);

  AWB_CCT_LOG("[ACDK_CCT_V2_OP_AWB_GET_GAIN]\n");

  *pAWBGain = m_rAWBOutput.rPreviewAWBGain;

  *a_pOutLen = sizeof(AWB_GAIN_T);

  AWB_CCT_LOG("[RGain] = %d\n", m_rAWBOutput.rPreviewAWBGain.i4R);
  AWB_CCT_LOG("[GGain] = %d\n", m_rAWBOutput.rPreviewAWBGain.i4G);
  AWB_CCT_LOG("[BGain] = %d\n", m_rAWBOutput.rPreviewAWBGain.i4B);

  return MTRUE;
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
MRESULT
AwbMgr::CCTOPAWBSetAWBGain(MVOID* a_pAWBGain) {
  // AWB_GAIN_T* pAWBGain = (AWB_GAIN_T*)a_pAWBGain;
  AWB_GAIN_T* pAWBGain = reinterpret_cast<AWB_GAIN_T*>(a_pAWBGain);

  AWB_CCT_LOG("[ACDK_CCT_V2_OP_AWB_SET_GAIN]\n");

  memcpy(&m_rAWBOutput.rAWBInfo.rRPG, pAWBGain, sizeof(AWB_GAIN_T));
  memcpy(&m_rAWBOutput.rAWBInfo.rPGN, pAWBGain, sizeof(AWB_GAIN_T));
  memcpy(&m_rAWBOutput.rAWBInfo.rCurrentAWBGain, pAWBGain, sizeof(AWB_GAIN_T));

  m_ISP_AWBInfo.rpg.i4R = m_ISP_AWBInfo.pgn.i4R =
      m_rAWBOutput.rAWBInfo.rCurrentAWBGain.i4R;
  m_ISP_AWBInfo.rpg.i4G = m_ISP_AWBInfo.pgn.i4G =
      m_rAWBOutput.rAWBInfo.rCurrentAWBGain.i4G;
  m_ISP_AWBInfo.rpg.i4B = m_ISP_AWBInfo.pgn.i4B =
      m_rAWBOutput.rAWBInfo.rCurrentAWBGain.i4B;

  setIspAwbInfo(m_u4SensorDev, m_rAWBOutput.rAWBInfo);

  AWB_CCT_LOG(
      "[%s()] awb_gain: %d/%d/%d, PreGain1: %d/%d/%d, RPG: %d/%d/%d, PGN: "
      "%d/%d/%d, bAWBLock: %d (m_bAWBLock:%d, m_eAWBMode:%d)\n",
      __FUNCTION__, m_rAWBOutput.rAWBInfo.rCurrentAWBGain.i4R,
      m_rAWBOutput.rAWBInfo.rCurrentAWBGain.i4G,
      m_rAWBOutput.rAWBInfo.rCurrentAWBGain.i4B,
      m_rAWBOutput.rAWBInfo.rPregain1.i4R, m_rAWBOutput.rAWBInfo.rPregain1.i4G,
      m_rAWBOutput.rAWBInfo.rPregain1.i4B, m_rAWBOutput.rAWBInfo.rRPG.i4R,
      m_rAWBOutput.rAWBInfo.rRPG.i4G, m_rAWBOutput.rAWBInfo.rRPG.i4B,
      m_rAWBOutput.rAWBInfo.rPGN.i4R, m_rAWBOutput.rAWBInfo.rPGN.i4G,
      m_rAWBOutput.rAWBInfo.rPGN.i4B, m_rAWBOutput.rAWBInfo.awb_lock,
      m_bAWBLock, m_eAWBMode);

  return MTRUE;
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
MRESULT
AwbMgr::CCTOPAWBApplyNVRAMParam(MVOID* a_pAWBNVRAM, MUINT32 u4CamScenarioMode) {
#if 0
  CAM_SCENARIO_T eCamScenarioMode =
      static_cast<CAM_SCENARIO_T>(u4CamScenarioMode);
  AWB_NVRAM_T* pAWBNVRAM = reinterpret_cast<AWB_NVRAM_T*>(a_pAWBNVRAM);

  // set nvram
  m_pNVRAM_3A->AWB[eCamScenarioMode] = *pAWBNVRAM;

  // apply rAWBNVRAM only when rAWBNVRAM is the same set with the new
  // one(pAWBNVRAM) ==> AWBNVRAMMapping[m_eCamScenarioMode] == u4CamScenarioMode
  MUINT32 u4AWBNVRAMIdx = AWBNVRAMMapping[m_eCamScenarioMode];
  AWB_CCT_LOG(
      "[ACDK_CCT_V2_OP_AWB_APPLY_CAMERA_PARA2] applyScenario(%d), "
      "currentScenario(%d) -> mappingScenario(%d) \n",
      (int)eCamScenarioMode, (int)m_eCamScenarioMode, u4AWBNVRAMIdx);

  if (u4AWBNVRAMIdx == eCamScenarioMode) {
    m_rAWBInitInput.rAWBNVRAM = *pAWBNVRAM;

    AWBWindowConfig(mAaoW, mAaoH);
    AWBStatConfig();

    // AWBAlgo_setAWBStatConfig(m_rAWBStatCfg[m_i4StrobeMode][m_u4SensorMode][m_eAWBMode],mAaoW,mAaoH);
    AWBAlgo_setAWBStatConfig(m_rAWBStatCfg[m_eAWBMode], mAaoW, mAaoH);

    // m_pIAwbAlgo->updateAWBParam(m_rAWBInitInput);

    AWBRAWPreGain1Config();

    m_bAWBModeChanged = MTRUE;
  }
#endif
  return MTRUE;
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
MRESULT
AwbMgr::CCTOPAWBApplyK71NVRAMParam(MVOID* a_pAWBNVRAM) {
#if 0
  NVRAM_CAMERA_3A_STRUCT* pNvram =
      reinterpret_cast<NVRAM_CAMERA_3A_STRUCT*>(a_pAWBNVRAM);
  memcpy(&m_pNVRAM_3A->AWB, &pNvram->AWB, sizeof(m_pNVRAM_3A->AWB));
  AWB_CCT_LOG(
      "[%s] pAWBNVRAM = %d/%d/%d  m_pNVRAM_3A->AWB= %d/%d/%d "
      "m_i4AWBNvramIdx:%d",
      __FUNCTION__, pNvram->AWB[0].rAlgoTuningParam.light_pref_gain[3][10].i4R,
      pNvram->AWB[0].rAlgoTuningParam.light_pref_gain[3][10].i4G,
      pNvram->AWB[0].rAlgoTuningParam.light_pref_gain[3][10].i4B,
      m_pNVRAM_3A->AWB[0].rAlgoTuningParam.light_pref_gain[3][10].i4R,
      m_pNVRAM_3A->AWB[0].rAlgoTuningParam.light_pref_gain[3][10].i4G,
      m_pNVRAM_3A->AWB[0].rAlgoTuningParam.light_pref_gain[3][10].i4B,
      m_i4AWBNvramIdx);
  memcpy(&m_rAWBInitInput.rAWBNVRAM, &pNvram->AWB,
         sizeof(m_rAWBInitInput.rAWBNVRAM));

  if (a_pAWBNVRAM != NULL) {
    // getSensorResolution();

    if (!AWBInit()) {
      AWB_CCT_LOG("AWBInit() fail\n");
      return MFALSE;
    }
  }
#endif
  return MTRUE;
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
MRESULT
AwbMgr::CCTOPAWBGetNVRAMParam(MVOID* a_pAWBNVRAM, MUINT32* a_pOutLen) {
  return MTRUE;
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
MRESULT
AwbMgr::CCTOPAWBGetNVRAMParam(MUINT32 a_u4ScenarioIdx, MVOID* a_pAWBNVRAM) {
  return MTRUE;
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
MRESULT
AwbMgr::CCTOPAWBSaveNVRAMParam() {
  return MTRUE;
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
MRESULT
AwbMgr::CCTOPAWBSetAWBMode(MINT32 a_AWBMode) {
  AWB_CCT_LOG("[ACDK_CCT_OP_AWB_SET_AWB_MODE]\n");

  // setAWBMode(a_AWBMode);

  lib3a_awb_mode_t eNewAWBMode = static_cast<lib3a_awb_mode_t>(a_AWBMode);

  if (m_eAWBMode != eNewAWBMode) {
    m_eAWBMode = eNewAWBMode;
    m_bAWBModeChanged = MTRUE;
    AWB_CCT_LOG("m_eAWBMode: %d\n", m_eAWBMode);
  }

  AWB_CCT_LOG("[AWB Mode] = %d\n", a_AWBMode);

  return MTRUE;
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
MRESULT
AwbMgr::CCTOPAWBGetAWBMode(MINT32* a_pAWBMode, MUINT32* a_pOutLen) {
  AWB_CCT_LOG("[ACDK_CCT_OP_AWB_GET_AWB_MODE]\n");

  *a_pAWBMode = getAWBMode();

  *a_pOutLen = sizeof(MINT32);

  AWB_CCT_LOG("[AWB Mode] = %d\n", *a_pAWBMode);

  return MTRUE;
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
MRESULT
AwbMgr::CCTOPAWBGetLightProb(MVOID* a_pAWBLightProb, MUINT32* a_pOutLen) {
#if 1  // acdk and awbMgr has different AWB_LIGHT_PROBABILITY_T define
  AWB_LIGHT_PROBABILITY_T pAWBLightProb;

  AWB_CCT_LOG("[ACDK_CCT_OP_AWB_GET_LIGHT_PROB] fixed size for ACDK\n");

  // m_pIAwbAlgo->getLightProb(pAWBLightProb);
  // m_pIAwbAlgo->awb_ctrl(MTKAWB_CMD_GET_LIGHT_PROB, &pAWBLightProb, NULL);
  awb_algo_ctrl((uint32_t)m_i4SensorIdx, AWB_ALGO_CTRL_GET_LIGHT_PROB,
                &pAWBLightProb, sizeof(pAWBLightProb), NULL, 0);

  *a_pOutLen = sizeof(MINT32) * AWB_LIGHT_NUM * 4;

  memcpy(a_pAWBLightProb, &pAWBLightProb, *a_pOutLen);

  return MTRUE;
#else
  AWB_LIGHT_PROBABILITY_T* pAWBLightProb =
      reinterpret_cast<AWB_LIGHT_PROBABILITY_T*>(a_pAWBLightProb);

  AWB_CCT_LOG("[ACDK_CCT_OP_AWB_GET_LIGHT_PROB]\n");

  m_pIAwbAlgo->getLightProb(*pAWBLightProb);

  *a_pOutLen = sizeof(AWB_LIGHT_PROBABILITY_T);

  return MTRUE;
#endif
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
MRESULT
AwbMgr::CCTOPAWBBypassCalibration(MBOOL bBypassCalibration) {
  m_bAWBCalibrationBypassed = bBypassCalibration;

  AWB_CCT_LOG("[AWB Calibration Bypass] = %d\n", m_bAWBCalibrationBypassed);

  return MTRUE;
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
MRESULT
AwbMgr::CCTOPFlashAWBApplyNVRAMParam(MVOID* a_pFlashAWBNVRAM) {
  AWB_CCT_LOG("[ACDK_CCT_OP_AWB_APPLY_FLASH_AWB_PARA]\n");

  return MTRUE;
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
MRESULT
AwbMgr::CCTOPFlashCalibrationSaveNVRAMParam() {
  return MTRUE;
}
