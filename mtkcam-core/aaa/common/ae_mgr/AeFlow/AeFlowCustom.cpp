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
#define LOG_TAG "AeFlowCustom_v4l2"

#include "AeFlow/AeFlowCustom.h"
#include <memory>

static std::array<MY_INST_AEFLOW, SENSOR_IDX_MAX> gMultiton;

IAeFlow* AeFlowCustom::getInstance(MINT32 sensor_idx) {
  CAM_ULOGMD("[%s] sensor_idx(0x%02x)", __FUNCTION__, sensor_idx);

  if (sensor_idx >= SENSOR_IDX_MAX || sensor_idx < 0) {
    CAM_ULOGME("[%s] Unsupport sensor Index:%d\n", __FUNCTION__, sensor_idx);
  }

  MY_INST_AEFLOW& rSingleton = gMultiton[sensor_idx];
  std::call_once(rSingleton.onceFlag, [&] {
    rSingleton.instance = std::make_unique<AeFlowCustom>(sensor_idx);
  });

  return rSingleton.instance.get();
}

AeFlowCustom::AeFlowCustom(MINT32 sensor_idx)
    : m_i4SensorIdx(sensor_idx),
      m_pIAeAlgo(NULL),
      m_i4AELogLevel(AE_LOG_LV_1),
      m_bTriggerFrameInfoUpdate(MFALSE),
      m_bTriggerOnchInfoUpdate(MFALSE),
      m_bTriggerAlgoCalculate(MFALSE) {
  m_pIAeAlgo = ICustomAeAlgo::getInstance(sensor_idx);
  m_rOutGroup = {0};
  m_rOutGroup.MainOutGroup.group = m_rOutGroup.MainOutInfo;
  m_rOutGroup.CtrlAEGroup.group = m_rOutGroup.CtrlAEInfo;
  m_rOutGroup.DebugAEGroup.group = m_rOutGroup.DebugAEInfo;
  AE_FLOW_LOGD("Enter AeFlowCustom - m_i4SensorIdx:%d", m_i4SensorIdx);
}

AeFlowCustom::~AeFlowCustom() {
  AE_FLOW_LOGD("Delete ~AeFlowCustom - m_i4SensorIdx:%d", m_i4SensorIdx);
}

MVOID
AeFlowCustom::init(MVOID* input, E_AE_ALGO_TYPE_T algo_type) {
  // log level
  char value[PROPERTY_VALUE_MAX] = {'\0'};
  NSCam::Utils::Properties::property_get("vendor.debug.ae_mgr.log.level", value,
                                         "1");
  switch (atoi(value)) {
    case 0:
      m_i4AELogLevel = AE_LOG_LV_0;
      break;
    case 1:
      m_i4AELogLevel = AE_LOG_LV_1;
      break;
    case 2:
      m_i4AELogLevel = AE_LOG_LV_2 | AE_LOG_LV_1;
      break;
    case 3:
    default:
      m_i4AELogLevel = AE_LOG_LV_3 | AE_LOG_LV_2 | AE_LOG_LV_1;
      break;
  }
  if (NSCam::Utils::Properties::property_get_int32(
          "vendor.debug.aaa.pvlog.enable", 0)) {
    m_i4AELogLevel = AE_LOG_LV_3 | AE_LOG_LV_2 | AE_LOG_LV_1;
  }
  // trigger reset
  m_bTriggerFrameInfoUpdate = MFALSE;
  m_bTriggerOnchInfoUpdate = MFALSE;
  m_bTriggerAlgoCalculate = MFALSE;
  // custom ae algo init
  AE_FLOW_CPU_INIT_GROUP_T* pInput =
      reinterpret_cast<AE_FLOW_CPU_INIT_GROUP_T*>(input);
  m_pIAeAlgo->CUS_AE_Algo_Init(
      reinterpret_cast<MVOID*>(&(pInput->InitInfoGroup)));
  AE_FLOW_LOGD("-\n");
}

MVOID
AeFlowCustom::start(MVOID* input) {
  // custom ae algo start
  AE_FLOW_CPU_START_GROUP_T* pInput =
      reinterpret_cast<AE_FLOW_CPU_START_GROUP_T*>(input);
  m_pIAeAlgo->CUS_AE_Algo_Init(
      reinterpret_cast<MVOID*>(&(pInput->InitRunTimeInfoGroup)));
  AE_FLOW_LOGD("-\n");
}

MVOID
AeFlowCustom::stop() {
  if (m_pIAeAlgo != NULL) {
    m_pIAeAlgo->CUS_AE_Algo_Reset();
    AE_FLOW_LOGD("Cust AE algo uninit\n");
  } else {
    AE_FLOW_LOGE("Cust AE Algo NULL\n");
  }
}

MVOID
AeFlowCustom::controltrigger(MUINT32 index, MBOOL btrigger) {
  E_AE_FLOW_CPU_TRIGER_T etrigger = (E_AE_FLOW_CPU_TRIGER_T)index;
  AE_FLOW_LOG(AE_LOG_LV_2, "m_i4SensorIdx:%d index:%d istrigger:%d\n",
              m_i4SensorIdx, index, btrigger);
  switch (etrigger) {
    case E_AE_FLOW_CPU_TRIGGER_FRAME_INFO_UPDATE:
      m_bTriggerFrameInfoUpdate = btrigger;
      break;
    case E_AE_FLOW_CPU_TRIGGER_ONCH_INFO_UPDATE:
      m_bTriggerOnchInfoUpdate = btrigger;
      break;
    case E_AE_FLOW_CPU_TRIGGER_ALGO_CALCULATE:
      m_bTriggerAlgoCalculate = btrigger;
      break;
    default:
      AE_FLOW_LOGW("[Warning] m_i4SensorIdx:%d index:%d\n", m_i4SensorIdx,
                   index);
      break;
  }
}

MBOOL
AeFlowCustom::calculateAE(MVOID* input, MVOID* output) {
  AE_FLOW_LOG(AE_LOG_LV_3, "trigger(perframe/runtime/calculate):%d/%d/%d\n",
              m_bTriggerFrameInfoUpdate, m_bTriggerOnchInfoUpdate,
              m_bTriggerAlgoCalculate);
  AE_FLOW_CPU_CALCULATE_GROUP_T* pInput =
      reinterpret_cast<AE_FLOW_CPU_CALCULATE_GROUP_T*>(input);
  AE_FLOW_ALGO_MAIN_OUT* pOutput =
      reinterpret_cast<AE_FLOW_ALGO_MAIN_OUT*>(output);

  if (m_bTriggerFrameInfoUpdate) {
    // custom ae algo ctrl, input perframe info
    m_pIAeAlgo->CUS_AE_Algo_Ctrl(
        AE_ALGO_CTRL_SET_VSYNC_INFO,
        reinterpret_cast<void*>(&(pInput->PerframeInfoGroup)), NULL);
    m_bTriggerFrameInfoUpdate = MFALSE;
  }
  if (m_bTriggerOnchInfoUpdate) {
    // custom ae algo ctrl, input onchange info
    m_pIAeAlgo->CUS_AE_Algo_Ctrl(
        AE_ALGO_CTRL_SET_RUN_TIME_INFO,
        reinterpret_cast<void*>(&(pInput->RunTimeInfoGroup)), NULL);
    m_bTriggerOnchInfoUpdate = MFALSE;
  }

  if (m_bTriggerAlgoCalculate) {
    AAA_TRACE_D("AeMgr_Cus_Algo_Main");
    // custom ae algo main, calculate ae
    AE_ALGO_COMMON_GROUP *OutGroup = &(m_rOutGroup.MainOutGroup);
    CLEAR_GROUP_INFO(OutGroup);
    PACK_INFO_IN_GROUP(OutGroup, pOutput->mMainOutDataExp,
                       ae_algo_main_out_exp, AE_ALGO_MAIN_OUT_EXP);
    PACK_INFO_IN_GROUP(OutGroup, pOutput->mMainOutDataIris,
                       ae_algo_main_out_iris, AE_ALGO_MAIN_OUT_IRIS);

    m_pIAeAlgo->CUS_AE_Algo_Main(
        reinterpret_cast<void*>(&(pInput->MainInInfoGroup)),
        reinterpret_cast<void*>(OutGroup));
    m_bTriggerAlgoCalculate = MFALSE;
    AAA_TRACE_END_D;
  } else {
    AE_FLOW_LOG(AE_LOG_LV_2,
                "Custom Algo is not triggered due to not get stat\n");
    return MFALSE;
  }

  AE_FLOW_LOG(AE_LOG_LV_3, "\n");
  return MTRUE;
}

MVOID
AeFlowCustom::getAEInfoForISP(AE_ALGO_INFO& ae_info,
                              ae_pipe_pf_cust& pipe_cust) {
  if (m_pIAeAlgo != NULL) {
    AE_ALGO_COMMON_GROUP *OutGroup = &(m_rOutGroup.CtrlAEGroup);
    CLEAR_GROUP_INFO(OutGroup);
    PACK_INFO_IN_GROUP(OutGroup, ae_info, AE_ALGO_INFO, AE_ALGO_INFO_OUT);
    PACK_INFO_IN_GROUP(OutGroup, pipe_cust, ae_pipe_pf_cust, AE_ALGO_INFO_CUST);

    m_pIAeAlgo->CUS_AE_Algo_Ctrl(AE_ALGO_CTRL_GET_AE_INFO, NULL,
                                 reinterpret_cast<void*>(OutGroup));
    AE_FLOW_LOG(AE_LOG_LV_3, "Get Cust AE Info for ISP\n");
  } else {
    AE_FLOW_LOGE("Cust AE Algo NULL\n");
  }
}

MVOID
AeFlowCustom::getDebugInfo(AE_ALGO_EXIF* exif_debug_info) {
  if (m_pIAeAlgo != NULL) {
    AE_ALGO_COMMON_GROUP *OutGroup = &(m_rOutGroup.DebugAEGroup);
    CLEAR_GROUP_INFO(OutGroup);
    PACK_INFO_IN_GROUP(OutGroup, *exif_debug_info,
                       AE_ALGO_EXIF, AE_ALGO_EXIF_OUT);

    m_pIAeAlgo->CUS_AE_Algo_Ctrl(AE_ALGO_CTRL_GET_EXIF_DATA, NULL,
                                 reinterpret_cast<void*>(OutGroup));
    AE_FLOW_LOG(AE_LOG_LV_3, "Get Cust AE Debug Info\n");
  } else {
    AE_FLOW_LOGE("Cust AE Algo NULL\n");
  }
}

MVOID
AeFlowCustom::setLastResult2Algo(MVOID* ResultGroup) {
  AE_FLOW_CPU_RESULT_GROUP_T* pInput =
      reinterpret_cast<AE_FLOW_CPU_RESULT_GROUP_T*>(ResultGroup);
  m_pIAeAlgo->CUS_AE_Algo_Ctrl(AE_ALGO_CTRL_SET_LAST_RESULT,
      reinterpret_cast<void*>(&(pInput->ResultInGroup)), NULL);
  AE_FLOW_LOG(AE_LOG_LV_3, "\n");
}
