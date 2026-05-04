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
#define LOG_TAG "stt_mgr_if_v4l2"

#ifndef ENABLE_MY_LOG
#define ENABLE_MY_LOG (1)
#endif

#include <stt_mgr_if.h>
#include <stt_mgr.h>
#include <memory>  // for unique_ptr<>
#include <vector>

static ISttMgr singleton;
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
ISttMgr& ISttMgr::GetInstance() {
  return singleton;
}

int32_t ISttMgr::Init(uint32_t sensor_idx,
                      const stt_init_info& stt_init_info) {
  if (NULL == SttMgr::GetInstance(sensor_idx)) {
    return MFALSE;
  } else {
    SttMgr::GetInstance(sensor_idx)->Init(stt_init_info);
  }
  return MTRUE;
}

int32_t ISttMgr::Uninit(uint32_t sensor_idx,
                        const stt_uninit_info& stt_uninit_info) {
  if (NULL == SttMgr::GetInstance(sensor_idx)) {
    return MFALSE;
  } else {
    SttMgr::GetInstance(sensor_idx)->Uninit(stt_uninit_info);
  }
  return MTRUE;
}

int32_t ISttMgr::Start(uint32_t sensor_idx,
                       const stt_start_info& stt_start_info) {
  if (NULL == SttMgr::GetInstance(sensor_idx)) {
    return MFALSE;
  } else {
    SttMgr::GetInstance(sensor_idx)->Start(stt_start_info);
  }
  return MTRUE;
}

int32_t ISttMgr::Stop(uint32_t sensor_idx,
                      const stt_stop_info& stt_stop_info) {
  if (NULL == SttMgr::GetInstance(sensor_idx)) {
    return MFALSE;
  } else {
    SttMgr::GetInstance(sensor_idx)->Stop(stt_stop_info);
  }
  return MTRUE;
}

int32_t ISttMgr::Config(uint32_t sensor_idx,
                        const stt_config_info& stt_config_info) {
  if (NULL == SttMgr::GetInstance(sensor_idx)) {
    return MFALSE;
  } else {
    SttMgr::GetInstance(sensor_idx)->Config(stt_config_info);
  }
  return MTRUE;
}

int32_t ISttMgr::SetParam(uint32_t sensor_idx,
                          const stt_input_info& stt_input_info) {
  if (NULL == SttMgr::GetInstance(sensor_idx)) {
    return MFALSE;
  } else {
    SttMgr::GetInstance(sensor_idx)->SetParam(stt_input_info);
  }
  return MTRUE;
}

int32_t ISttMgr::DoCalculation(uint32_t sensor_idx,
                               const stt_calc_info& stt_calc_info) {
  if (NULL == SttMgr::GetInstance(sensor_idx)) {
    return MFALSE;
  } else {
    SttMgr::GetInstance(sensor_idx)->DoCalculation(stt_calc_info);
  }
  return MTRUE;
}

int32_t ISttMgr::GetResult(uint32_t sensor_idx,
                           std::unique_ptr<std::vector<uint8_t>>& output) {
  if (NULL == SttMgr::GetInstance(sensor_idx)) {
    return MFALSE;
  } else {
    return SttMgr::GetInstance(sensor_idx)->GetResult(output);
  }
}

int32_t ISttMgr::SetStatPtr(uint32_t sensor_idx,
                            void* pStatBuf) {
  if (NULL == SttMgr::GetInstance(sensor_idx)) {
    return MFALSE;
  } else {
    SttMgr::GetInstance(sensor_idx)->SetStatPtr(pStatBuf);
  }
  return MTRUE;
}

int32_t ISttMgr::OfflineCalculate(uint32_t sensor_idx,
                                  offline_stat_info& stt_offline_info) {
  if (NULL == SttMgr::GetInstance(sensor_idx)) {
    return MFALSE;
  } else {
    SttMgr::GetInstance(sensor_idx)->OfflineCalculate(stt_offline_info);
  }
  return MTRUE;
}

int32_t ISttMgr::LightWeightReConfig(uint32_t sensor_idx,
                        const stt_config_info& stt_config_info) {
  if (NULL == SttMgr::GetInstance(sensor_idx)) {
    return MFALSE;
  } else {
    SttMgr::GetInstance(sensor_idx)->LightWeightReConfig(stt_config_info);
  }
  return MTRUE;
}

int32_t ISttMgr::SetCustomExtendParam(uint32_t sensor_idx, void* param) {
  if (NULL == SttMgr::GetInstance(sensor_idx)) {
    return MFALSE;
  } else {
    SttMgr::GetInstance(sensor_idx)->SetCustomExtendParam(param);
  }
  return 0;
}

int32_t ISttMgr::SetCustomExtendStats(uint32_t sensor_idx, void* param) {
  if (NULL == SttMgr::GetInstance(sensor_idx)) {
    return MFALSE;
  } else {
    SttMgr::GetInstance(sensor_idx)->SetCustomExtendStats(param);
  }
  return 0;
}

int32_t ISttMgr::SendSttCtrl(eSttCtrl ctrl_enum,
                             void* ctrl_in, int size_in,
                             void* ctrl_out, int size_out) {
  int32_t ret = 0;
  stt_Group* group_in = reinterpret_cast<stt_Group*>(ctrl_in);
  stt_Group* group_out = reinterpret_cast<stt_Group*>(ctrl_out);
  switch (ctrl_enum) {
    case SttCtrl_Init:
      Init(*reinterpret_cast<uint32_t*>(group_in->units[0].data),
           *reinterpret_cast<stt_init_info*>(group_in->units[1].data));
      break;
    case SttCtrl_Uninit:
      Uninit(*reinterpret_cast<uint32_t*>(group_in->units[0].data),
             *reinterpret_cast<stt_uninit_info*>(group_in->units[1].data));
      break;
    case SttCtrl_Start:
      Start(*reinterpret_cast<uint32_t*>(group_in->units[0].data),
            *reinterpret_cast<stt_start_info*>(group_in->units[1].data));
      break;
    case SttCtrl_Stop:
      Stop(*reinterpret_cast<uint32_t*>(group_in->units[0].data),
           *reinterpret_cast<stt_stop_info*>(group_in->units[1].data));
      break;
    case SttCtrl_Config:
      Config(*reinterpret_cast<uint32_t*>(group_in->units[0].data),
             *reinterpret_cast<stt_config_info*>(group_in->units[1].data));
      break;
    case SttCtrl_SetParam:
      SetParam(*reinterpret_cast<uint32_t*>(group_in->units[0].data),
               *reinterpret_cast<stt_input_info*>(group_in->units[1].data));
      break;
    case SttCtrl_DoCalculation:
      DoCalculation(*reinterpret_cast<uint32_t*>(group_in->units[0].data),
                    *reinterpret_cast<stt_calc_info*>(group_in->units[1].data));
      break;
    case SttCtrl_GetResult:
      ret = GetResult(
        *reinterpret_cast<uint32_t*>(group_in->units[0].data),
        *reinterpret_cast<std::unique_ptr<std::vector<uint8_t>>*>
                          (group_in->units[1].data));
      break;
    case SttCtrl_SetStatPtr:
      SetStatPtr(*reinterpret_cast<uint32_t*>(group_in->units[0].data),
                (group_in->units[1].data));
      break;
    case SttCtrl_OfflineCalculate:
      OfflineCalculate(
        *reinterpret_cast<uint32_t*>(group_in->units[0].data),
        *reinterpret_cast<offline_stat_info*>(group_in->units[1].data));
      break;
    case SttCtrl_LightWeightReConfig:
      LightWeightReConfig(*reinterpret_cast<uint32_t*>(group_in->units[0].data),
             *reinterpret_cast<stt_config_info*>(group_in->units[1].data));
      break;
    case SttCtrl_SetCustomCalcInfo:
      SetCustomExtendParam(
        *reinterpret_cast<uint32_t*>(group_in->units[0].data),
        reinterpret_cast<void*>(group_in->units[1].data));
      break;
    case SttCtrl_SetCustomExtendStats:
      SetCustomExtendStats(
        *reinterpret_cast<uint32_t*>(group_in->units[0].data),
        reinterpret_cast<void*>(group_in->units[1].data));
      break;
    default:
      break;
  }

  return ret;
}
