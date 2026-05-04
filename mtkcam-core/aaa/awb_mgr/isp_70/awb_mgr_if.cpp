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
#define LOG_TAG "awb_mgr_if_v4l2"

#ifndef ENABLE_MY_LOG
#define ENABLE_MY_LOG (1)
#endif

#include <awb_mgr_if.h>
#include <awb_mgr.h>
#include <vector>

static IAwbMgr singleton;
// using namespace NS3Av3;

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
IAwbMgr& IAwbMgr::GetInstance() {
  return singleton;
}

int32_t IAwbMgr::Init(uint32_t sensor_idx,
                      const awb_init_info_t& awb_init_info) {
  if (NULL == AwbMgr::GetInstance(sensor_idx)) {
    return MFALSE;
  } else {
    AwbMgr::GetInstance(sensor_idx)->Init(awb_init_info);
  }
  return 0;
}

int32_t IAwbMgr::Uninit(uint32_t sensor_idx,
                        const awb_uninit_info_t& awb_uninit_info) {
  if (NULL == AwbMgr::GetInstance(sensor_idx)) {
    return MFALSE;
  } else {
    AwbMgr::GetInstance(sensor_idx)->Uninit(awb_uninit_info);
  }
  return 0;
}

int32_t IAwbMgr::Start(uint32_t sensor_idx,
                       const awb_start_info_t& awb_start_info) {
  if (NULL == AwbMgr::GetInstance(sensor_idx)) {
    return MFALSE;
  } else {
    AwbMgr::GetInstance(sensor_idx)->Start(awb_start_info);
  }
  return 0;
}

int32_t IAwbMgr::Stop(uint32_t sensor_idx,
                      const awb_stop_info_t& awb_stop_info) {
  if (NULL == AwbMgr::GetInstance(sensor_idx)) {
    return MFALSE;
  } else {
    AwbMgr::GetInstance(sensor_idx)->Stop(awb_stop_info);
  }
  return 0;
}

int32_t IAwbMgr::PrepareConfigInfo(uint32_t sensor_idx,
                                   const awb_config_info_t& awb_config_info,
                                   awb_pre_config_info_t* awb_pre_config_info) {
  if (NULL == AwbMgr::GetInstance(sensor_idx)) {
    return MFALSE;
  } else {
    AwbMgr::GetInstance(sensor_idx)->PrepareConfigInfo(awb_config_info,
                                                       awb_pre_config_info);
  }
  return 0;
}

int32_t IAwbMgr::Config(uint32_t sensor_idx,
                        const awb_config_info_t& awb_config_info) {
  if (NULL == AwbMgr::GetInstance(sensor_idx)) {
    return MFALSE;
  } else {
    AwbMgr::GetInstance(sensor_idx)->Config(awb_config_info);
  }
  return 0;
}

int32_t IAwbMgr::PostConfig(uint32_t sensor_idx,
                        const awb_input_info_t& awb_input_info) {
  if (NULL == AwbMgr::GetInstance(sensor_idx)) {
    return MFALSE;
  } else {
    AwbMgr::GetInstance(sensor_idx)->PostConfig(awb_input_info);
  }
  return 0;
}

int32_t IAwbMgr::SetParam(uint32_t sensor_idx,
                          const awb_input_info_t& awb_input_info) {
  if (NULL == AwbMgr::GetInstance(sensor_idx)) {
    return MFALSE;
  } else {
    AwbMgr::GetInstance(sensor_idx)->SetParam(awb_input_info);
  }
  return 0;
}

int32_t IAwbMgr::DoCalculation(uint32_t sensor_idx,
                               const awb_calc_info_t& awb_calc_info) {
  if (NULL == AwbMgr::GetInstance(sensor_idx)) {
    return MFALSE;
  } else {
    AwbMgr::GetInstance(sensor_idx)->DoCalculation(awb_calc_info);
  }
  return 0;
}

int32_t IAwbMgr::DoPostCalculation(uint32_t sensor_idx,
                  const awb_post_calc_info_t& awb_post_calc_info) {
  if (NULL == AwbMgr::GetInstance(sensor_idx)) {
    return MFALSE;
  } else {
    AwbMgr::GetInstance(sensor_idx)->DoPostCalculation(awb_post_calc_info);
  }
  return 0;
}

int32_t IAwbMgr::GetResult(uint32_t sensor_idx,
                           std::vector<uint8_t>* const output) {
  if (NULL == AwbMgr::GetInstance(sensor_idx)) {
    return MFALSE;
  } else {
    AwbMgr::GetInstance(sensor_idx)->GetResult(output);
  }
  return 0;
}

int32_t IAwbMgr::AWBCtrl(uint32_t sensor_idx,
                         EAWBctrl_enum cmd, void* p_in, void* p_out) {
  if (NULL == AwbMgr::GetInstance(sensor_idx)) {
    return MFALSE;
  } else {
    AwbMgr::GetInstance(sensor_idx)->AWBCtrl(cmd, p_in, p_out);
  }
  return 0;
}

int32_t IAwbMgr::GetStaticInfo(uint32_t sensor_idx,
                               awb_static_info* static_info) {
  if (NULL == AwbMgr::GetInstance(sensor_idx)) {
    return MFALSE;
  } else {
    AwbMgr::GetInstance(sensor_idx)->GetStaticInfo(static_info);
  }
  return 0;
}

int32_t IAwbMgr::SetCustomParam(uint32_t sensor_idx, void* param) {
  if (NULL == AwbMgr::GetInstance(sensor_idx)) {
    return MFALSE;
  } else {
    AwbMgr::GetInstance(sensor_idx)->SetCustomParam(param);
  }
  return 0;
}

int32_t IAwbMgr::SetCustomExtendParam(uint32_t sensor_idx, void* param) {
  if (NULL == AwbMgr::GetInstance(sensor_idx)) {
    return MFALSE;
  } else {
    AwbMgr::GetInstance(sensor_idx)->SetCustomExtendParam(param);
  }
  return 0;
}

int32_t IAwbMgr::SetCustomFlashCalcParam(uint32_t sensor_idx, void* param) {
  if (NULL == AwbMgr::GetInstance(sensor_idx)) {
    return MFALSE;
  } else {
    AwbMgr::GetInstance(sensor_idx)->SetCustomFlashCalcParam(param);
  }
  return 0;
}

int32_t IAwbMgr::DoCustomResume(uint32_t sensor_idx, void* param) {
  if (NULL == AwbMgr::GetInstance(sensor_idx)) {
    return MFALSE;
  } else {
    AwbMgr::GetInstance(sensor_idx)->DoCustomResume(param);
  }
  return 0;
}

int32_t IAwbMgr::GetSKipFlashCalc(uint32_t sensor_idx, bool* param) {
  if (NULL == AwbMgr::GetInstance(sensor_idx)) {
    return MFALSE;
  } else {
    AwbMgr::GetInstance(sensor_idx)->GetSKipFlashCalc(param);
  }
  return 0;
}

int32_t IAwbMgr::SendAWBCtrl(eAWBCtrl ctrl_enum,
                             void* ctrl_in, int size_in,
                             void* ctrl_out, int size_out) {
  int32_t ret = 0;
  awb_Group* group_in = reinterpret_cast<awb_Group*>(ctrl_in);
  awb_Group* group_out = reinterpret_cast<awb_Group*>(ctrl_out);
  switch (ctrl_enum) {
    case AWBCtrl_Init:
      Init(*reinterpret_cast<uint32_t*>(group_in->units[0].data),
        *reinterpret_cast<awb_init_info_t*>(group_in->units[1].data));
      break;
    case AWBCtrl_Uninit:
      Uninit(*reinterpret_cast<uint32_t*>(group_in->units[0].data),
        *reinterpret_cast<awb_uninit_info_t*>(group_in->units[1].data));
      break;
    case AWBCtrl_Start:
      Start(*reinterpret_cast<uint32_t*>(group_in->units[0].data),
        *reinterpret_cast<awb_start_info_t*>(group_in->units[1].data));
      break;
    case AWBCtrl_Stop:
      Stop(*reinterpret_cast<uint32_t*>(group_in->units[0].data),
        *reinterpret_cast<awb_stop_info_t*>(group_in->units[1].data));
      break;
    case AWBCtrl_PrepareConfigInfo:
      PrepareConfigInfo(*reinterpret_cast<uint32_t*>(group_in->units[0].data),
        *reinterpret_cast<awb_config_info_t*>(group_in->units[1].data),
        reinterpret_cast<awb_pre_config_info_t*>(group_in->units[2].data));
      break;
    case AWBCtrl_Config:
      Config(*reinterpret_cast<uint32_t*>(group_in->units[0].data),
        *reinterpret_cast<awb_config_info_t*>(group_in->units[1].data));
      break;
    case AWBCtrl_PostConfig:
      PostConfig(*reinterpret_cast<uint32_t*>(group_in->units[0].data),
        *reinterpret_cast<awb_input_info_t*>(group_in->units[1].data));
      break;
    case AWBCtrl_SetParam:
      SetParam(*reinterpret_cast<uint32_t*>(group_in->units[0].data),
        *reinterpret_cast<awb_input_info_t*>(group_in->units[1].data));
      break;
    case AWBCtrl_DoCalculation:
      DoCalculation(*reinterpret_cast<uint32_t*>(group_in->units[0].data),
        *reinterpret_cast<awb_calc_info_t*>(group_in->units[1].data));
      break;
    case AWBCtrl_DoPostCalculation:
      DoPostCalculation(*reinterpret_cast<uint32_t*>(group_in->units[0].data),
        *reinterpret_cast<awb_post_calc_info_t*>(group_in->units[1].data));
      break;
    case AWBCtrl_GetResult:
      GetResult(*reinterpret_cast<uint32_t*>(group_in->units[0].data),
        reinterpret_cast<std::vector<uint8_t>*>(group_in->units[1].data));
      break;
    case AWBCtrl_GetStaticInfo:
      GetStaticInfo(*reinterpret_cast<uint32_t*>(group_in->units[0].data),
        reinterpret_cast<awb_static_info*>(group_in->units[1].data));
      break;
    case AWBCtrl_SetCustomParam:
      SetCustomParam(*reinterpret_cast<uint32_t*>(group_in->units[0].data),
        reinterpret_cast<void*>(group_in->units[1].data));
      break;
    case AWBCtrl_SetCustomCalcInfo:
      SetCustomExtendParam(
        *reinterpret_cast<uint32_t*>(group_in->units[0].data),
        reinterpret_cast<void*>(group_in->units[1].data));
      break;
    case AWBCtrl_SetCustomFlashCalcInfo:
      SetCustomFlashCalcParam(
        *reinterpret_cast<uint32_t*>(group_in->units[0].data),
        reinterpret_cast<void*>(group_in->units[1].data));
      break;
    case AWBCtrl_DoCustomResume:
      DoCustomResume(*reinterpret_cast<uint32_t*>(group_in->units[0].data),
        reinterpret_cast<void*>(group_in->units[1].data));
      break;
    case AWBCtrl_GetSkipFlashCalc:
      GetSKipFlashCalc(*reinterpret_cast<uint32_t*>(group_in->units[0].data),
        reinterpret_cast<bool*>(group_in->units[1].data));
    default:
      break;
  }

  return ret;
}

int32_t IAwbMgr::CCTOPAWBEnable(uint32_t sensor_idx) {
  int32_t ret = 0;
  if (NULL == AwbMgr::GetInstance(sensor_idx)) {
    ret = MFALSE;
  } else {
    ret = AwbMgr::GetInstance(sensor_idx)->CCTOPAWBEnable();
  }
  return ret;
}

int32_t IAwbMgr::CCTOPAWBDisable(uint32_t sensor_idx) {
  int32_t ret = 0;
  if (NULL == AwbMgr::GetInstance(sensor_idx)) {
    ret = MFALSE;
  } else {
    ret = AwbMgr::GetInstance(sensor_idx)->CCTOPAWBDisable();
  }
  return ret;
}


int32_t IAwbMgr::CCTOPAWBGetEnableInfo(uint32_t sensor_idx,
                                       int32_t* a_pEnableAWB,
                                       uint32_t* a_pOutLen) {
  int32_t ret = 0;
  if (NULL == AwbMgr::GetInstance(sensor_idx)) {
    ret = MFALSE;
  } else {
    ret = AwbMgr::GetInstance(sensor_idx)->CCTOPAWBGetEnableInfo(
                                          a_pEnableAWB, a_pOutLen);
  }
  return ret;
}

int32_t IAwbMgr::CCTOPAWBGetAWBGain(uint32_t sensor_idx,
                                    void* a_pAWBGain,
                                    uint32_t* a_pOutLen) {
  int32_t ret = 0;
  if (NULL == AwbMgr::GetInstance(sensor_idx)) {
    ret = MFALSE;
  } else {
    ret = AwbMgr::GetInstance(sensor_idx)->CCTOPAWBGetAWBGain(
                                          a_pAWBGain, a_pOutLen);
  }
  return ret;
}

int32_t IAwbMgr::CCTOPAWBSetAWBGain(uint32_t sensor_idx, void* a_pAWBGain) {
  int32_t ret = 0;
  if (NULL == AwbMgr::GetInstance(sensor_idx)) {
    ret = MFALSE;
  } else {
    ret = AwbMgr::GetInstance(sensor_idx)->CCTOPAWBSetAWBGain(a_pAWBGain);
  }
  return ret;
}

int32_t IAwbMgr::CCTOPAWBApplyNVRAMParam(uint32_t sensor_idx,
                                         void* a_pAWBNVRAM,
                                         uint32_t u4CamScenarioMode) {
  int32_t ret = 0;
  if (NULL == AwbMgr::GetInstance(sensor_idx)) {
    ret = MFALSE;
  } else {
    ret = AwbMgr::GetInstance(sensor_idx)->CCTOPAWBApplyNVRAMParam(
                                          a_pAWBNVRAM, u4CamScenarioMode);
  }
  return ret;
}

int32_t IAwbMgr::CCTOPAWBGetNVRAMParam(uint32_t sensor_idx,
                                       void* a_pAWBNVRAM,
                                       uint32_t* a_pOutLen) {
  int32_t ret = 0;
  if (NULL == AwbMgr::GetInstance(sensor_idx)) {
    ret = MFALSE;
  } else {
    ret = AwbMgr::GetInstance(sensor_idx)->CCTOPAWBGetNVRAMParam(
                                          a_pAWBNVRAM, a_pOutLen);
  }
  return ret;
}

int32_t IAwbMgr::CCTOPAWBGetNVRAMParam(uint32_t sensor_idx,
                                       uint32_t scenario_idx,
                                       void* a_pAWBNVRAM) {
  int32_t ret = 0;
  if (NULL == AwbMgr::GetInstance(sensor_idx)) {
    ret = MFALSE;
  } else {
    ret = AwbMgr::GetInstance(sensor_idx)->CCTOPAWBGetNVRAMParam(
                                          scenario_idx, a_pAWBNVRAM);
  }
  return ret;
}

int32_t IAwbMgr::CCTOPAWBSaveNVRAMParam(uint32_t sensor_idx) {
  int32_t ret = 0;
  if (NULL == AwbMgr::GetInstance(sensor_idx)) {
    ret = MFALSE;
  } else {
    ret = AwbMgr::GetInstance(sensor_idx)->CCTOPAWBSaveNVRAMParam();
  }
  return ret;
}

int32_t IAwbMgr::CCTOPAWBSetAWBMode(uint32_t sensor_idx, int32_t a_AWBMode) {
  int32_t ret = 0;
  if (NULL == AwbMgr::GetInstance(sensor_idx)) {
    ret = MFALSE;
  } else {
    ret = AwbMgr::GetInstance(sensor_idx)->CCTOPAWBSetAWBMode(a_AWBMode);
  }
  return ret;
}

int32_t IAwbMgr::CCTOPAWBGetAWBMode(uint32_t sensor_idx,
                                    int32_t* a_pAWBMode,
                                    uint32_t* a_pOutLen) {
  int32_t ret = 0;
  if (NULL == AwbMgr::GetInstance(sensor_idx)) {
    ret = MFALSE;
  } else {
    ret = AwbMgr::GetInstance(sensor_idx)->CCTOPAWBGetAWBMode(
                                          a_pAWBMode, a_pOutLen);
  }
  return ret;
}

int32_t IAwbMgr::CCTOPAWBGetLightProb(uint32_t sensor_idx,
                                      void* a_pAWBLightProb,
                                      uint32_t* a_pOutLen) {
  int32_t ret = 0;
  if (NULL == AwbMgr::GetInstance(sensor_idx)) {
    ret = MFALSE;
  } else {
    ret = AwbMgr::GetInstance(sensor_idx)->CCTOPAWBGetLightProb(
                                          a_pAWBLightProb, a_pOutLen);
  }
  return ret;
}

int32_t IAwbMgr::CCTOPAWBBypassCalibration(uint32_t sensor_idx,
                                           bool bBypassCalibration) {
  int32_t ret = 0;
  if (NULL == AwbMgr::GetInstance(sensor_idx)) {
    ret = MFALSE;
  } else {
    ret = AwbMgr::GetInstance(sensor_idx)->CCTOPAWBBypassCalibration(
                                          bBypassCalibration);
  }
  return ret;
}

int32_t IAwbMgr::CCTOPFlashAWBApplyNVRAMParam(uint32_t sensor_idx,
                                              void* a_pFlashAWBNVRAM) {
  int32_t ret = 0;
  if (NULL == AwbMgr::GetInstance(sensor_idx)) {
    ret = MFALSE;
  } else {
    ret = AwbMgr::GetInstance(sensor_idx)->CCTOPFlashAWBApplyNVRAMParam(
                                          a_pFlashAWBNVRAM);
  }
  return ret;
}

int32_t IAwbMgr::CCTOPFlashCalibrationSaveNVRAMParam(uint32_t sensor_idx) {
  int32_t ret = 0;
  if (NULL == AwbMgr::GetInstance(sensor_idx)) {
    ret = MFALSE;
  } else {
    ret = AwbMgr::GetInstance(sensor_idx)->
                  CCTOPFlashCalibrationSaveNVRAMParam();
  }
  return ret;
}

int32_t IAwbMgr::CCTOPAWBApplyK71NVRAMParam(uint32_t sensor_idx,
                                            void* a_pAWBNVRAM) {
  int32_t ret = 0;
  if (NULL == AwbMgr::GetInstance(sensor_idx)) {
    ret = MFALSE;
  } else {
    ret = AwbMgr::GetInstance(sensor_idx)->CCTOPAWBApplyK71NVRAMParam(
                                          a_pAWBNVRAM);
  }
  return ret;
}
