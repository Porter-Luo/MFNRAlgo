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
#define LOG_TAG "AeFlowDefault_v4l2"

#include "AeFlow/AeFlowDefault.h"
#include <memory>

static std::array<MY_INST_AEFLOW, SENSOR_IDX_MAX> gMultiton;

IAeFlow* AeFlowDefault::getInstance(MINT32 sensor_idx) {
  CAM_ULOGMD("[%s] sensor_idx(0x%02x)", __FUNCTION__, sensor_idx);

  if (sensor_idx >= SENSOR_IDX_MAX || sensor_idx < 0) {
    CAM_ULOGME("[%s] Unsupport sensor Index:%d\n", __FUNCTION__, sensor_idx);
  }

  MY_INST_AEFLOW& rSingleton = gMultiton[sensor_idx];
  std::call_once(rSingleton.onceFlag, [&] {
    rSingleton.instance = std::make_unique<AeFlowDefault>(sensor_idx);
  });

  return rSingleton.instance.get();
}

AeFlowDefault::AeFlowDefault(MINT32 sensor_idx)
    : m_i4SensorIdx(sensor_idx),
      m_eCamID(sensor_idx),
      m_i4AELogLevel(AE_LOG_LV_1),
      m_bTriggerFrameInfoUpdate(MFALSE),
      m_bTriggerOnchInfoUpdate(MFALSE),
      m_bTriggerAlgoCalculate(MFALSE) {
  m_rOutGroup = {0};
  m_rOutGroup.MainOutGroup.group = m_rOutGroup.MainOutInfo;
  m_rOutGroup.CtrlAEGroup.group = m_rOutGroup.CtrlAEInfo;
  m_rOutGroup.DebugAEGroup.group = m_rOutGroup.DebugAEInfo;
  m_rOutGroup.AEExtOutGroup.group = m_rOutGroup.AEExtOutInfo;
  m_rExtOut = {0};
  AE_FLOW_LOGD("Enter AeFlowDefault - m_eCamID:%d", m_eCamID);
}

AeFlowDefault::~AeFlowDefault() {
  AE_FLOW_LOGD("Delete ~AeFlowDefault - m_eCamID:%d", m_eCamID);
}

MVOID
AeFlowDefault::init(MVOID* input, E_AE_ALGO_TYPE_T algo_type) {
  AE_FLOW_LOGD("+ m_eCamID:%d\n", (MUINT32)m_eCamID);
  // set platform
  AE_ALGO_PLATFORM_ENUM platform = AE_ALGO_PLATFORM_7_0;

  #if defined(PLATFORM_ISP7S)
  platform = AE_ALGO_PLATFORM_7_0;
  #elif defined(PLATFORM_ISP71)
  platform = AE_ALGO_PLATFORM_7_0;
  #else
  platform = AE_ALGO_PLATFORM_7_0;
  #endif

  AE_ALGO_COMMON_INFO SetPlatformInfo = {};
  SetPlatformInfo.size = sizeof(AE_ALGO_PLATFORM_ENUM);
  SetPlatformInfo.ptr = &platform;
  ae_algo_ctrl((MUINT32)AE_ALGO_CTRL_SET_PLATFORM, m_eCamID,
               reinterpret_cast<void*>(&(SetPlatformInfo)),
               sizeof(AE_ALGO_COMMON_INFO), 0, 0);
  ae_algo_init(m_eCamID,
               reinterpret_cast<void*>(&(SetPlatformInfo)),
               sizeof(AE_ALGO_COMMON_INFO));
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
  // ae algo init
  AE_FLOW_CPU_INIT_GROUP_T* pInput =
      reinterpret_cast<AE_FLOW_CPU_INIT_GROUP_T*>(input);

  ae_algo_init(m_eCamID,
               reinterpret_cast<void*>(&(pInput->InitInfoGroup)),
               sizeof(AE_ALGO_COMMON_GROUP));

  AE_FLOW_LOGD("-\n");
}

MVOID
AeFlowDefault::getInitSetting(MVOID* ae_set_input, MVOID* ae_ext_output) {
  AE_FLOW_CPU_INIT_SET_GROUP_T* pInput =
      reinterpret_cast<AE_FLOW_CPU_INIT_SET_GROUP_T*>(ae_set_input);
  ae_algo_main_out_exp* pOutput =
      reinterpret_cast<ae_algo_main_out_exp*>(ae_ext_output);
  AE_ALGO_COMMON_GROUP *OutGroup = &(m_rOutGroup.AEExtOutGroup);
  CLEAR_GROUP_INFO(OutGroup);
  PACK_INFO_IN_GROUP(OutGroup, *pOutput,
                     ae_ext_exp_trans_out, AE_EXT_EXP_TRANS_OUT);
  ae_algo_ext((MUINT32)AE_EXT_CTRL_GET_EXP_SETTING, m_eCamID,
              reinterpret_cast<void*>(&(pInput->ExtInGroup)),
              sizeof(AE_ALGO_COMMON_GROUP),
              reinterpret_cast<void*>(OutGroup),
              sizeof(AE_ALGO_COMMON_GROUP));
  AE_FLOW_LOG(AE_LOG_LV_3, "[%s()] cnt(in/out):%d/%d\n", __FUNCTION__,
              pInput->ExtInGroup.count, OutGroup->count);

  m_rExtOut = *pOutput;
}

MVOID
AeFlowDefault::start(MVOID* input) {
  AE_FLOW_LOGD("+\n");
  // ae algo start
  AE_FLOW_CPU_START_GROUP_T* pInput =
      reinterpret_cast<AE_FLOW_CPU_START_GROUP_T*>(input);
  // ae algo init, input init setting info (work around)
  AE_ALGO_COMMON_GROUP* InitInfoGroup = &(pInput->InitInfoGroup);
  // ae_algo_init_ctrl
  ae_algo_init_ctrl* pCtrl =
     reinterpret_cast<ae_algo_init_ctrl*>(InitInfoGroup->group[1].ptr);
  memcpy(&(pCtrl->init_setting), &(m_rExtOut.output_setting),
         sizeof(ae_exp_setting_tbl));
  memcpy(&(pCtrl->init_calc), &(m_rExtOut.output_calc),
         sizeof(ae_calc_setting_tbl));

  ae_algo_init(m_eCamID,
               reinterpret_cast<void*>(InitInfoGroup),
               sizeof(AE_ALGO_COMMON_GROUP));
  // ae algo ctrl, input onchange info
  ae_algo_ctrl((MUINT32)AE_ALGO_CTRL_SET_RUN_TIME_INFO, m_eCamID,
               reinterpret_cast<void*>(&(pInput->InitRunTimeInfoGroup)),
               sizeof(AE_ALGO_COMMON_GROUP), 0, 0);

  AE_FLOW_LOGD("-\n");
}

MVOID
AeFlowDefault::stop() {
  AE_FLOW_LOGD("\n");
}

MBOOL
AeFlowDefault::queryStatus(MUINT32 index) {
  E_AE_FLOW_CPU_STATUS_T eStatus = (E_AE_FLOW_CPU_STATUS_T)index;
  switch (eStatus) {
    default:
      AE_FLOW_LOGW("[Warning] m_eCamID:%d index:%d\n", m_eCamID, index);
      return MFALSE;
  }
}

MVOID
AeFlowDefault::controltrigger(MUINT32 index, MBOOL btrigger) {
  E_AE_FLOW_CPU_TRIGER_T etrigger = (E_AE_FLOW_CPU_TRIGER_T)index;
  AE_FLOW_LOG(AE_LOG_LV_2, "m_eCamID:%d index:%d istrigger:%d\n", m_eCamID,
              index, btrigger);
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
      AE_FLOW_LOGW("[Warning] m_eCamID:%d index:%d\n", m_eCamID, index);
      break;
  }
}

MBOOL
AeFlowDefault::calculateAE(MVOID* input, MVOID* output) {
  AE_FLOW_LOG(AE_LOG_LV_3, "m_eCamID:%d\n", (MUINT32)m_eCamID);
  AE_FLOW_CPU_CALCULATE_GROUP_T* pInput =
      reinterpret_cast<AE_FLOW_CPU_CALCULATE_GROUP_T*>(input);
  AE_FLOW_ALGO_MAIN_OUT* pOutput =
      reinterpret_cast<AE_FLOW_ALGO_MAIN_OUT*>(output);

  if (m_bTriggerFrameInfoUpdate) {
    // ae algo ctrl, input perframe info
    ae_algo_ctrl((MUINT32)AE_ALGO_CTRL_SET_VSYNC_INFO, m_eCamID,
                 reinterpret_cast<void*>(&(pInput->PerframeInfoGroup)),
                 sizeof(AE_ALGO_COMMON_GROUP), 0, 0);
    m_bTriggerFrameInfoUpdate = MFALSE;
  }
  if (m_bTriggerOnchInfoUpdate) {
    // ae algo ctrl, input onchange info
    ae_algo_ctrl((MUINT32)AE_ALGO_CTRL_SET_RUN_TIME_INFO, m_eCamID,
                 reinterpret_cast<void*>(&(pInput->RunTimeInfoGroup)),
                 sizeof(AE_ALGO_COMMON_GROUP), 0, 0);
    m_bTriggerOnchInfoUpdate = MFALSE;
  }

  if (m_bTriggerAlgoCalculate) {
    AAA_TRACE_D("AeMgr_Ae_Algo_Main");
    // ae algo main, calculate ae
    AE_ALGO_COMMON_GROUP *OutGroup = &(m_rOutGroup.MainOutGroup);
    CLEAR_GROUP_INFO(OutGroup);
    PACK_INFO_IN_GROUP(OutGroup, pOutput->mMainOutDataExp,
                       ae_algo_main_out_exp, AE_ALGO_MAIN_OUT_EXP);
    PACK_INFO_IN_GROUP(OutGroup, pOutput->mMainOutDataIris,
                       ae_algo_main_out_iris, AE_ALGO_MAIN_OUT_IRIS);

    ae_algo_main(m_eCamID, reinterpret_cast<void*>(&(pInput->MainInInfoGroup)),
                 sizeof(AE_ALGO_COMMON_GROUP),
                 reinterpret_cast<void*>(OutGroup),
                 sizeof(AE_ALGO_COMMON_GROUP));
    AAA_TRACE_END_D;
    m_bTriggerAlgoCalculate = MFALSE;
  } else {
    AE_FLOW_LOG(AE_LOG_LV_2, "Algo is not triggered due to not get ccu stat\n");
    return MFALSE;
  }
  AE_FLOW_LOG(AE_LOG_LV_3, "\n");

  return MTRUE;
}

MVOID
AeFlowDefault::getAEInfoForISP(AE_ALGO_INFO& ae_info,
                               ae_pipe_pf_cust& pipe_cust) {
  AE_ALGO_COMMON_GROUP *OutGroup = &(m_rOutGroup.CtrlAEGroup);
  CLEAR_GROUP_INFO(OutGroup);
  PACK_INFO_IN_GROUP(OutGroup, ae_info, AE_ALGO_INFO, AE_ALGO_INFO_OUT);
  pipe_cust.cust_enable = 0;

  ae_algo_ctrl((MUINT32)AE_ALGO_CTRL_GET_AE_INFO, m_eCamID, 0, 0,
               reinterpret_cast<void*>(OutGroup),
               sizeof(AE_ALGO_COMMON_GROUP));
  AE_FLOW_LOG(AE_LOG_LV_3, "\n");
}

MVOID
AeFlowDefault::getDebugInfo(AE_ALGO_EXIF* exif_debug_info) {
  clock_t t;
  t = clock();
  if (t == -1) {
    AE_FLOW_LOGW("clock() failed\n");
  }
  AE_ALGO_COMMON_GROUP *OutGroup = &(m_rOutGroup.DebugAEGroup);
  CLEAR_GROUP_INFO(OutGroup);
  PACK_INFO_IN_GROUP(OutGroup, *exif_debug_info,
                     AE_ALGO_EXIF, AE_ALGO_EXIF_OUT);

  // AE_ALGO_CTRL_EXIF_INFO exif_debug_info;
  // exif_debug_info.exif_info = reinterpret_cast<AE_DEBUG_INFO_T*>(exif_info);
  // exif_debug_info.exif_data =
  // reinterpret_cast<AE_DEBUG_DATA_T*>(dbg_data_info);
  ae_algo_ctrl((MUINT32)AE_ALGO_CTRL_GET_EXIF_DATA, m_eCamID, 0, 0,
               reinterpret_cast<void*>(OutGroup),
               sizeof(AE_ALGO_COMMON_GROUP));
  AE_FLOW_LOG(AE_LOG_LV_3, "\n");

  t = clock() - t;
  // if this function takes over 33ms, print warning log
  float t_timeMs = static_cast<float>(t)*1000/CLOCKS_PER_SEC;
  AE_FLOW_LOG_IF(t_timeMs >= 33,
    "[warning] execute time:%.3f ms\n", t_timeMs);
}

MVOID
AeFlowDefault::setLastResult2Algo(MVOID* ResultGroup) {
  AE_FLOW_CPU_RESULT_GROUP_T* pInput =
      reinterpret_cast<AE_FLOW_CPU_RESULT_GROUP_T*>(ResultGroup);
  ae_algo_ctrl((MUINT32)AE_ALGO_CTRL_SET_LAST_RESULT, m_eCamID,
               reinterpret_cast<void*>(&(pInput->ResultInGroup)),
               sizeof(AE_ALGO_COMMON_GROUP), 0, 0);
  AE_FLOW_LOG(AE_LOG_LV_3, "\n");
}
