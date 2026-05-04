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
#define LOG_TAG "ae_cct_feature_v4l2"

#ifndef ENABLE_MY_LOG
#define ENABLE_MY_LOG (1)
#endif

#include <ae_mgr/ae_mgr.h>

typedef struct {
  UINT32 u4ExposureMode;
  UINT32 u4Eposuretime;   // !<: Exposure time in ms
  UINT32 u4GainMode;      // 0: AfeGain; 1: ISO
  UINT32 u4AfeGain;       // !<: AFE digital gain
  UINT32 u4IspGain;       // !< Raw gain
  UINT32 u4ISO;
  UINT16 u2FrameRate;
  UINT16 u2FlareGain;     // 128 base
  UINT16 u2FlareValue;
  UINT16 u2CaptureFlareGain;
  UINT16 u2CaptureFlareValue;
  MBOOL  bFlareAuto;
}ACDK_AE_MODE_CFG_T;

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
MINT32
AeMgr::CCTOPAEHintCCTEnabled() {
  AE_LOGD("ACDK_CCT_V2_OP_AE_HINT_CCT_ENABLED]\n");

  m_bCCTEnable = MTRUE;

  AE_LOGD("HintCCTEnabled()\n");
  return S_AE_OK;
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
MINT32
AeMgr::CCTOPAEEnable() {
  AE_LOGD("[ACDK_CCT_V2_OP_AE_ENABLE_AUTO_RUN]\n");

  m_bEnableAE = MTRUE;

  AE_LOGD("enableAE()\n");
  return S_AE_OK;
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
MINT32
AeMgr::CCTOPAEDisable() {
  AE_LOGD("[ACDK_CCT_V2_OP_AE_DISABLE_AUTO_RUN]\n");

  m_bEnableAE = MFALSE;

  AE_LOGD("disableAE()\n");
  return S_AE_OK;
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
MINT32
AeMgr::CCTOPAEGetEnableInfo(MINT32* a_pEnableAE, MUINT32* a_pOutLen) {
  AE_LOGD("[ACDK_CCT_OP_AE_GET_ENABLE_INFO]\n");

  *a_pEnableAE = m_bEnableAE;
  *a_pOutLen = sizeof(MINT32);

  AE_LOGD("AE Enable = %d\n", *a_pEnableAE);
  return S_AE_OK;
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
MINT32
AeMgr::CCTOPAESetSceneMode(MINT32 a_AEScene) {
  AE_LOGD("[ACDK_CCT_OP_DEV_AE_SET_SCENE_MODE]\n");

  setSceneMode((MUINT32)a_AEScene);

  AE_LOGD("[AE Scene] = %d\n", a_AEScene);

  return S_AE_OK;
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
MINT32
AeMgr::CCTOPAEGetAEScene(MINT32* a_pAEScene, MUINT32* a_pOutLen) {
  AE_LOGD("[ACDK_CCT_V2_OP_AE_GET_SCENE_MODE]\n");

  *a_pAEScene = m_eAEScene;

  *a_pOutLen = sizeof(MINT32);

  AE_LOGD("[AE Scene] = %d\n", *a_pAEScene);

  return S_AE_OK;
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
MINT32
AeMgr::CCTOPAESetMeteringMode(MINT32 a_AEMeteringMode) {
  AE_LOGD("[ACDK_CCT_V2_OP_AE_SET_METERING_MODE]\n");

  setAEMeteringMode((MUINT32)a_AEMeteringMode);

  AE_LOGD("[AE Metering Mode] = %d\n", a_AEMeteringMode);
  return S_AE_OK;
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
MINT32
AeMgr::CCTOSetCaptureParams(MVOID* a_pAEExpParam) {
  AE_LOGD("[CCTOSetCaptureParams]\n");
  AE_MODE_CFG_T cap_mode;
  ACDK_AE_MODE_CFG_T* pcfg_in;
  pcfg_in = reinterpret_cast<ACDK_AE_MODE_CFG_T*>(a_pAEExpParam);

  cap_mode.u4ExposureMode = pcfg_in->u4ExposureMode;
  cap_mode.u4Eposuretime = pcfg_in->u4Eposuretime;

  // Set sensor gain
  if (pcfg_in->u4GainMode == 0) {  // AfeGain and isp gain
    cap_mode.u4AfeGain = pcfg_in->u4AfeGain;
    cap_mode.u4IspGain = pcfg_in->u4IspGain;
  } else {  // ISO
    if (m_rAeHwCfgCurrent.mini_iso != 0) {
      cap_mode.u4AfeGain =
          (pcfg_in->u4ISO * AE_GAIN_BASE_AFE) / m_rAeHwCfgCurrent.mini_iso;
    } else {
      AE_LOGD("NVRAM is NULL\n");
      cap_mode.u4AfeGain = AE_GAIN_BASE_AFE;
    }
    cap_mode.u4IspGain = AE_GAIN_BASE_ISP;
  }

  cap_mode.u2FrameRate = pcfg_in->u2FrameRate;
  cap_mode.u4RealISO = pcfg_in->u4ISO;

  AE_LOGD("[CCTOSetCaptureParams] -- Cap. Exp Mode = %d\n",
          cap_mode.u4ExposureMode);
  AE_LOGD("[CCTOSetCaptureParams] -- Cap. Exp Time = %d\n",
          cap_mode.u4Eposuretime);
  AE_LOGD("[CCTOSetCaptureParams] -- Cap. Gain Mode = %d\n",
          pcfg_in->u4GainMode);
  AE_LOGD("[CCTOSetCaptureParams] -- Cap. Afe Gain = %d\n", cap_mode.u4AfeGain);
  AE_LOGD("[CCTOSetCaptureParams] -- Cap. Isp Gain = %d\n", cap_mode.u4IspGain);
  AE_LOGD("[CCTOSetCaptureParams] -- Cap. Frame Rate = %d\n",
          cap_mode.u2FrameRate);
  AE_LOGD("[CCTOSetCaptureParams] -- Cap. ISO = %d\n", cap_mode.u4RealISO);

  updateCaptureParams(cap_mode);
  return S_AE_OK;
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
MINT32
AeMgr::CCTOGetCaptureParams(MVOID* a_pAEExpParam) {
  AE_LOGD("[CCTOGetCaptureParams]\n");
  ACDK_AE_MODE_CFG_T* pout_cfg;
  pout_cfg = reinterpret_cast<ACDK_AE_MODE_CFG_T*>(a_pAEExpParam);
  AE_MODE_CFG_T ae_mode;

  getCaptureParams(ae_mode);

  AE_LOGD("[CCTOGetCaptureParams] -- Cap. Exp Mode = %d\n",
          ae_mode.u4ExposureMode);
  AE_LOGD("[CCTOGetCaptureParams] -- Cap Exp Time = %d\n",
          ae_mode.u4Eposuretime);
  AE_LOGD("[CCTOGetCaptureParams] -- Cap Afe Gain = %d\n", ae_mode.u4AfeGain);
  AE_LOGD("[CCTOGetCaptureParams] -- Cap Isp Gain = %d\n", ae_mode.u4IspGain);
  AE_LOGD("[CCTOGetCaptureParams] -- Cap Frame Rate = %d\n",
          ae_mode.u2FrameRate);
  AE_LOGD("[CCTOGetCaptureParams] -- Cap ISO = %d\n", ae_mode.u4RealISO);

  pout_cfg->u4ExposureMode = ae_mode.u4ExposureMode;
  pout_cfg->u4Eposuretime = ae_mode.u4Eposuretime;
  pout_cfg->u4GainMode = 0;
  pout_cfg->u4AfeGain = ae_mode.u4AfeGain;
  pout_cfg->u4IspGain = ae_mode.u4IspGain;
  pout_cfg->u4ISO = ae_mode.u4RealISO;
  pout_cfg->u2FrameRate = ae_mode.u2FrameRate;

  return S_AE_OK;
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
MINT32
AeMgr::CCTOPAEGetExpParam(MVOID* a_pAEExpParamIn,
                          MVOID* a_pAEExpParamOut,
                          MUINT32* a_pOutLen) {
  AE_LOGD("[ACDK_CCT_V2_OP_AE_GET_AUTO_EXPO_PARA]\n");
  AE_MODE_CFG_T ae_mode;

  memset(&ae_mode, 0, sizeof(AE_MODE_CFG_T));

  getPreviewParams(ae_mode);

  ACDK_AE_MODE_CFG_T* pAEExpParamIn;
  pAEExpParamIn = reinterpret_cast<ACDK_AE_MODE_CFG_T*>(a_pAEExpParamIn);
  ACDK_AE_MODE_CFG_T* pAEExpParamOut;
  pAEExpParamOut = reinterpret_cast<ACDK_AE_MODE_CFG_T*>(a_pAEExpParamOut);

  pAEExpParamOut->u4GainMode = pAEExpParamIn->u4GainMode;
  AE_LOGD("[Gain Mode] = %d\n", pAEExpParamOut->u4GainMode);
  pAEExpParamOut->u4AfeGain = ae_mode.u4AfeGain;
  AE_LOGD("[AFE Gain] = %d\n", pAEExpParamOut->u4AfeGain);
  pAEExpParamOut->u4IspGain = ae_mode.u4IspGain;
  AE_LOGD("[Isp Gain] = %d\n", pAEExpParamOut->u4IspGain);

  if (m_rAeHwCfgCurrent.mini_iso != 0) {
    pAEExpParamOut->u4ISO =
        ae_mode.u4IspGain *
        (((ae_mode.u4AfeGain * m_rAeHwCfgCurrent.mini_iso) + AE_GAIN_BASE_AFE >>
          1) /
         AE_GAIN_BASE_AFE) /
        AE_GAIN_BASE_AFE;
  } else {
    AE_LOGD("NVRAM is NULL\n");
    pAEExpParamOut->u4ISO =
        ae_mode.u4IspGain *
        (((ae_mode.u4AfeGain * 100) + AE_GAIN_BASE_AFE >> 1) /
         AE_GAIN_BASE_AFE) /
        AE_GAIN_BASE_AFE;
  }
  AE_LOGD("[ISO] = %d\n", pAEExpParamOut->u4ISO);
  pAEExpParamOut->u4ExposureMode = ae_mode.u4ExposureMode;
  AE_LOGD("[Exp Mode] = %d\n", pAEExpParamOut->u4ExposureMode);
  pAEExpParamOut->u4Eposuretime = ae_mode.u4Eposuretime;
  AE_LOGD("[Exp Time] = %d\n", pAEExpParamOut->u4Eposuretime);

  *a_pOutLen = sizeof(ACDK_AE_MODE_CFG_T);

  return S_AE_OK;
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
MINT32
AeMgr::CCTOPAEGetMeteringMode(MINT32* a_pAEMEteringMode, MUINT32* a_pOutLen) {
  AE_LOGD("[ACDK_CCT_V2_OP_AE_GET_METERING_RESULT]\n");

  *a_pAEMEteringMode = m_eAEMeterMode;

  *a_pOutLen = sizeof(MUINT32);

  AE_LOGD("[AE Metering Mode] = %d\n", *a_pAEMEteringMode);

  return S_AE_OK;
}

/*******************************************************************************
 *
 ********************************************************************************/
MINT32
AeMgr::CCTOPAEGetCurrentEV(MINT32* a_pAECurrentEV, MUINT32* a_pOutLen) {
  AE_LOGD("[ACDK_CCT_OP_DEV_AE_GET_EV_CALIBRATION]\n");

  *a_pAECurrentEV = m_i4BVvalue;
  *a_pOutLen = sizeof(MINT32);

  AE_LOGD("[AE Current EV] = %d\n", *a_pAECurrentEV);

  return S_AE_OK;
}

/*******************************************************************************
 *
 ********************************************************************************/
MINT32
AeMgr::CCTOPAELockExpSetting() {
  AE_LOGD("[ACDK_CCT_OP_AE_LOCK_EXPOSURE_SETTING]\n");

  m_bLockExposureSetting = TRUE;

  return S_AE_OK;
}

/*******************************************************************************
 *
 ********************************************************************************/
MINT32
AeMgr::CCTOPAEUnLockExpSetting() {
  AE_LOGD("[ACDK_CCT_OP_AE_UNLOCK_EXPOSURE_SETTING]\n");

  m_bLockExposureSetting = FALSE;

  return S_AE_OK;
}
