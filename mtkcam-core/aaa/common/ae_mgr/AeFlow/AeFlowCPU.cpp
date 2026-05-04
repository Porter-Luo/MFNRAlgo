/* Copyright Statement:
 *
 * This software/firmware and related documentation ("MediaTek Software") are
 * protected under relevant copyright laws. The information contained herein
 * is confidential and proprietary to MediaTek Inc. and/or its licensors.
 * Without the prior written permission of MediaTek inc. and/or its licensors,
 * any reproduction, modification, use or disclosure of MediaTek Software,
 * and information contained herein, in whole or in part, shall be strictly
 * prohibited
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
#define LOG_TAG "AeFlowCPU_v4l2"

#include "AeFlow/AeFlowCPU.h"
#include <memory>
#include "AeFlowCustom.h"
#include "AeFlowDefault.h"

static std::array<MY_INST_AEFLOW, SENSOR_IDX_MAX> gMultiton;

IAeFlow* AeFlowCPU::getInstance(MINT32 sensor_idx) {
  CAM_ULOGMD("[%s] sensor_idx(0x%02x)", __FUNCTION__, sensor_idx);

  if (sensor_idx >= SENSOR_IDX_MAX || sensor_idx < 0) {
    CAM_ULOGME("[%s] Unsupport sensor Index: %d\n", __FUNCTION__, sensor_idx);
  }

  MY_INST_AEFLOW& rSingleton = gMultiton[sensor_idx];
  std::call_once(rSingleton.onceFlag, [&] {
    rSingleton.instance = std::make_unique<AeFlowCPU>(sensor_idx);
  });

  return rSingleton.instance.get();
}

AeFlowCPU::AeFlowCPU(MINT32 sensor_idx)
    : m_i4SensorIdx(sensor_idx),
      m_eCPUAlgoType(E_AE_ALGO_CPU_DEFAULT),
      m_pAeFlowDefault(NULL),
      m_pAeFlowCustom(NULL) {
  m_pAeFlowDefault = AeFlowDefault::getInstance(sensor_idx);
  m_pAeFlowCustom = AeFlowCustom::getInstance(sensor_idx);
  AE_FLOW_LOGD("Enter AeFlowCPU");
}

MVOID
AeFlowCPU::init(MVOID* input, E_AE_ALGO_TYPE_T algo_type) {
  m_eCPUAlgoType = algo_type;
  if (m_eCPUAlgoType == E_AE_ALGO_CPU_CUSTOM)
    m_pAeFlowCustom->init(input, E_AE_ALGO_CPU_CUSTOM);
  else
    m_pAeFlowDefault->init(input, E_AE_ALGO_CPU_DEFAULT);
}

MVOID
AeFlowCPU::getInitSetting(MVOID* ae_set_input, MVOID* ae_ext_output) {
  m_pAeFlowDefault->getInitSetting(ae_set_input, ae_ext_output);
}

MVOID
AeFlowCPU::start(MVOID* input) {
  if (m_eCPUAlgoType == E_AE_ALGO_CPU_CUSTOM)
    m_pAeFlowCustom->start(input);
  else
    m_pAeFlowDefault->start(input);
}

MVOID
AeFlowCPU::stop() {
  if (m_eCPUAlgoType == E_AE_ALGO_CPU_CUSTOM)
    m_pAeFlowCustom->stop();
  else
    m_pAeFlowDefault->stop();
}

MBOOL
AeFlowCPU::queryStatus(MUINT32 index) {
  // if (m_eCPUAlgoType == E_AE_ALGO_CPU_CUSTOM)
  //  return m_pAeFlowCustom->queryStatus(index);
  // else
  return m_pAeFlowDefault->queryStatus(index);
}

MVOID
AeFlowCPU::controltrigger(MUINT32 index, MBOOL btrigger) {
  if (m_eCPUAlgoType == E_AE_ALGO_CPU_CUSTOM)
    m_pAeFlowCustom->controltrigger(index, btrigger);
  else
    m_pAeFlowDefault->controltrigger(index, btrigger);
}

MBOOL
AeFlowCPU::calculateAE(MVOID* input, MVOID* output) {
  if (m_eCPUAlgoType == E_AE_ALGO_CPU_CUSTOM)
    return m_pAeFlowCustom->calculateAE(input, output);
  else
    return m_pAeFlowDefault->calculateAE(input, output);
}

MVOID
AeFlowCPU::getAEInfoForISP(AE_ALGO_INFO& ae_info, ae_pipe_pf_cust& pipe_cust) {
  if (m_eCPUAlgoType == E_AE_ALGO_CPU_CUSTOM)
    m_pAeFlowCustom->getAEInfoForISP(ae_info, pipe_cust);
  else
    m_pAeFlowDefault->getAEInfoForISP(ae_info, pipe_cust);
}

MVOID
AeFlowCPU::getDebugInfo(AE_ALGO_EXIF* exif_debug_info) {
  if (m_eCPUAlgoType == E_AE_ALGO_CPU_CUSTOM)
    m_pAeFlowCustom->getDebugInfo(exif_debug_info);
  else
    m_pAeFlowDefault->getDebugInfo(exif_debug_info);
}

MVOID
AeFlowCPU::setLastResult2Algo(MVOID* last_result) {
  if (m_eCPUAlgoType == E_AE_ALGO_CPU_CUSTOM)
    m_pAeFlowCustom->setLastResult2Algo(last_result);
  else
    m_pAeFlowDefault->setLastResult2Algo(last_result);
}

AeFlowCPU::~AeFlowCPU() {
  AE_FLOW_LOGD("Delete ~AeFlowCPU -");
}
