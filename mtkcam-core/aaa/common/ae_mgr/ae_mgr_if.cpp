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
MEDIATEK'S OPTION,
TO REVISE OR REPLACE THE MEDIATEK SOFTWARE AT ISSUE, OR REFUND ANY SOFTWARE
LICENSE
 *     FEES OR SERVICE CHARGE PAID BY BUYER TO MEDIATEK FOR SUCH MEDIATEK
SOFTWARE AT ISSUE.
 *
 *     THE TRANSACTION CONTEMPLATED HEREUNDER SHALL BE CONSTRUED IN ACCORDANCE
WITH THE LAWS
 *     OF THE STATE OF CALIFORNIA, USA, EXCLUDING ITS CONFLICT OF LAWS
PRINCIPLES.
 ************************************************************************************************/
#include <ae_mgr_if.h>
#include "ae_mgr/ae_mgr.h"

/* define */
#define LOG_TAG "ae_mgr_if_v4l2"

static IAeMgr singleton;
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
IAeMgr& IAeMgr::getInstance() {
  return singleton;
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
MRESULT IAeMgr::init(uint32_t sensor_idx, uint32_t sensor_dev) {
  return AeMgr::getInstance(sensor_idx)
      .init(sensor_idx, (NSAeMgr::ESensorDev_T)sensor_dev);
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
MRESULT IAeMgr::Start(uint32_t sensor_idx, const ae_config_info& start) {
  return AeMgr::getInstance(sensor_idx).Start();
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
MRESULT IAeMgr::uninit(uint32_t sensor_idx) {
  return AeMgr::getInstance(sensor_idx).uninit();
}
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
MRESULT IAeMgr::Stop(uint32_t sensor_idx) {
  return AeMgr::getInstance(sensor_idx).Stop();
}
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
MRESULT IAeMgr::Resume(uint32_t sensor_idx) {
  return AeMgr::getInstance(sensor_idx).Resume();
}
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
MRESULT IAeMgr::Pause(uint32_t sensor_idx) {
  return AeMgr::getInstance(sensor_idx).Pause();
}
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
MRESULT IAeMgr::doCapAE(uint32_t sensor_idx, const void* input) {
  return AeMgr::getInstance(sensor_idx).doCapAE(input);
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
MRESULT IAeMgr::doCalcAE(uint32_t sensor_idx, const void* input) {
  return AeMgr::getInstance(sensor_idx).doPvAE_v2(input);
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
int32_t IAeMgr::CCTOPAEHintCCTEnabled(uint32_t sensor_idx) {
  return AeMgr::getInstance(sensor_idx).CCTOPAEHintCCTEnabled();
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
int32_t IAeMgr::CCTOPAEEnable(uint32_t sensor_idx) {
  return AeMgr::getInstance(sensor_idx).CCTOPAEEnable();
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
int32_t IAeMgr::CCTOPAEDisable(uint32_t sensor_idx) {
  return AeMgr::getInstance(sensor_idx).CCTOPAEDisable();
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
int32_t IAeMgr::CCTOPAEGetEnableInfo(uint32_t sensor_idx,
                                     int32_t* a_pEnableAE,
                                     uint32_t* a_pOutLen) {
  return AeMgr::getInstance(sensor_idx)
      .CCTOPAEGetEnableInfo(a_pEnableAE, a_pOutLen);
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
int32_t IAeMgr::CCTOPAESetAEScene(uint32_t sensor_idx, int32_t a_AEScene) {
  return AeMgr::getInstance(sensor_idx).CCTOPAESetSceneMode(a_AEScene);
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
int32_t IAeMgr::CCTOPAEGetAEScene(uint32_t sensor_idx,
                                  int32_t* a_pAEScene,
                                  uint32_t* a_pOutLen) {
  return AeMgr::getInstance(sensor_idx)
      .CCTOPAEGetAEScene(a_pAEScene, a_pOutLen);
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
int32_t IAeMgr::CCTOPAESetMeteringMode(uint32_t sensor_idx,
                                       int32_t a_AEMeteringMode) {
  return AeMgr::getInstance(sensor_idx)
      .CCTOPAESetMeteringMode(a_AEMeteringMode);
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
int32_t IAeMgr::CCTOPAEGetExpParam(uint32_t sensor_idx,
                                   void* a_pAEExpParamIn,
                                   void* a_pAEExpParamOut,
                                   uint32_t* a_pOutLen) {
  return AeMgr::getInstance(sensor_idx)
      .CCTOPAEGetExpParam(a_pAEExpParamIn, a_pAEExpParamOut, a_pOutLen);
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
int32_t IAeMgr::CCTOPAEGetMeteringMode(uint32_t sensor_idx,
                                       int32_t* a_pAEMEteringMode,
                                       uint32_t* a_pOutLen) {
  return AeMgr::getInstance(sensor_idx)
      .CCTOPAEGetMeteringMode(a_pAEMEteringMode, a_pOutLen);
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
int32_t IAeMgr::CCTOPAEGetCurrentEV(uint32_t sensor_idx,
                                    int32_t* a_pAECurrentEV,
                                    uint32_t* a_pOutLen) {
  return AeMgr::getInstance(sensor_idx)
      .CCTOPAEGetCurrentEV(a_pAECurrentEV, a_pOutLen);
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
int32_t IAeMgr::CCTOPAELockExpSetting(uint32_t sensor_idx) {
  return AeMgr::getInstance(sensor_idx).CCTOPAELockExpSetting();
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
int32_t IAeMgr::CCTOPAEUnLockExpSetting(uint32_t sensor_idx) {
  return AeMgr::getInstance(sensor_idx).CCTOPAEUnLockExpSetting();
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
int32_t IAeMgr::CCTOSetCaptureParams(uint32_t sensor_idx, void* a_pAEExpParam) {
  return AeMgr::getInstance(sensor_idx).CCTOSetCaptureParams(a_pAEExpParam);
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
int32_t IAeMgr::CCTOGetCaptureParams(uint32_t sensor_idx, void* a_pAEExpParam) {
  return AeMgr::getInstance(sensor_idx).CCTOGetCaptureParams(a_pAEExpParam);
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
MRESULT IAeMgr::GetAEResult(uint32_t sensor_idx,
                            AE_RESULT_T** pAeResultOut,
                            uint32_t mock_mode) {
  return AeMgr::getInstance(sensor_idx).GetAEResult(pAeResultOut, mock_mode);
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
MRESULT IAeMgr::sendBufferInfo(uint32_t sensor_idx, MINTPTR info_type,
                               MINTPTR info_ptr) {
  return AeMgr::getInstance(sensor_idx).sendBufferInfo(info_type, info_ptr);
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
MRESULT IAeMgr::sendAECtrl(uint32_t sensor_idx,
                           EAECtrl_T eAECtrl,
                           intptr_t iArg1,
                           intptr_t iArg2,
                           intptr_t iArg3,
                           intptr_t iArg4) {
  return AeMgr::getInstance(sensor_idx)
      .sendAECtrl(eAECtrl, iArg1, iArg2, iArg3, iArg4);
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
MRESULT IAeMgr::setAEParams(uint32_t sensor_idx, const ae_input_info& param) {
  return AeMgr::getInstance(sensor_idx).setAEParams(param);
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
MRESULT IAeMgr::setAEStatPtr(uint32_t sensor_idx, void* pAEStatBuf) {
  return AeMgr::getInstance(sensor_idx).setAEStatPtr(pAEStatBuf);
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
MRESULT IAeMgr::updateDualCamAESetting(
    uint32_t sensor_idx, MBOOL bIsMasterCam,
    DUALCAM_AE_SETTING_UPDATE_TYPE update_type) {
  return AeMgr::getInstance(sensor_idx).updateDualCamAESetting(bIsMasterCam,
    update_type);
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
int32_t IAeMgr::SendAECtrl_V2(eAECtrl ctrl_enum,
                              void* ctrl_in, int size_in,
                              void* ctrl_out, int size_out) {
  int32_t ret = 0;
  ae_Group* group_in = reinterpret_cast<ae_Group*>(ctrl_in);
  ae_Group* group_out = reinterpret_cast<ae_Group*>(ctrl_out);
  switch (ctrl_enum) {
    case AECtrl_init:
      init(*reinterpret_cast<uint32_t*>(group_in->units[0].data),
           *reinterpret_cast<uint32_t*>(group_in->units[1].data));
      break;
    case AECtrl_Start:
      AeMgr::getInstance(*reinterpret_cast<uint32_t*>(group_in->units[0].data))
                          .setAIShutterDB(group_in->units[2].data);
      Start(*reinterpret_cast<uint32_t*>(group_in->units[0].data),
            *reinterpret_cast<ae_config_info*>(group_in->units[1].data));
      break;
    case AECtrl_doCapAE:
      doCapAE(*reinterpret_cast<uint32_t*>(group_in->units[0].data),
              group_in->units[1].data);
      break;
    case AECtrl_doCalcAE:
      doCalcAE(*reinterpret_cast<uint32_t*>(group_in->units[0].data),
              group_in->units[1].data);
      break;
    case AECtrl_doAE:
      // doAE(*reinterpret_cast<uint32_t*>(group_in->units[0].data),
      //        group_in->units[1].data);
      break;
    case AECtrl_GetAEResult:
      GetAEResult(*reinterpret_cast<uint32_t*>(group_in->units[0].data),
                  reinterpret_cast<AE_RESULT_T**>(group_in->units[1].data),
                  *reinterpret_cast<uint32_t*>(group_in->units[2].data));
      break;
    case AECtrl_Stop:
      Stop(*reinterpret_cast<uint32_t*>(group_in->units->data));
      break;
    case AECtrl_uninit:
      uninit(*reinterpret_cast<uint32_t*>(group_in->units->data));
      break;
    case AECtrl_sendBufferInfo:
      sendBufferInfo(*reinterpret_cast<uint32_t*>(group_in->units[0].data),
                     reinterpret_cast<MINTPTR>(group_in->units[1].data),
                     reinterpret_cast<MINTPTR>(group_in->units[2].data));
      break;
    case AECtrl_setAEParams:
      setAEParams(*reinterpret_cast<uint32_t*>(group_in->units[0].data),
                  *reinterpret_cast<ae_input_info*>(group_in->units[1].data));
      break;
    case AECtrl_setAEStatPtr:
      setAEStatPtr(*reinterpret_cast<uint32_t*>(group_in->units[0].data),
                   group_in->units[1].data);
      break;
    case AECtrl_Resume:
      Resume(*reinterpret_cast<uint32_t*>(group_in->units->data));
      break;
    case AECtrl_Pause:
      Pause(*reinterpret_cast<uint32_t*>(group_in->units->data));
      break;
    case AECtrl_LightStart:  // do nothing for dx-1, IF align dx-3
      // Start(*reinterpret_cast<uint32_t*>(group_in->units[0].data),
      //      *reinterpret_cast<ae_config_info*>(group_in->units[1].data));
      break;
    default:
      break;
  }
  return ret;
}
