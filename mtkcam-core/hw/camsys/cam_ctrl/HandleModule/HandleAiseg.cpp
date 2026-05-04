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
 * MediaTek Inc. (C) 2020. All rights reserved.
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

#define LOG_TAG "MtkCam/CamCtrl"

#include "../../../../hw/camsys/cam_ctrl/HandleModule/HandleAiseg.h"

#include <vector>
#include <string>

#include "mtkcam-interfaces/hw/sensor/IHalSensor.h"

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
namespace NSCam {
namespace camsys {
namespace camctrl {

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
// HandleAaa_HAL_T
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++

/******************************************************************************
 *
 ******************************************************************************/
template <>
void HandleAiseg_HAL_T::getModuleImpInstance(void) {
  LL1("[CAM_HANDLE][getInstance-HalAiseg]");
  //
  mspAiseg = AisegHal::createInstance(mSensorID);
  //
  LL1("[CAM_HANDLE][getInstance-HalAiseg] done");
  Handle_Settle::setActive();
}

/******************************************************************************
 *
 ******************************************************************************/
template <>
void HandleAiseg_HAL_T::putModuleImpInstance(void) {
  LL1("[CAM_HANDLE][putInstance-HalAiseg]");
  if (mspAiseg) {
    mspAiseg.reset();
  }
  LL1("[CAM_HANDLE][putInstance-HalAiseg] done");
}

/******************************************************************************
 *
 ******************************************************************************/
template <>
int32_t HandleAiseg_HAL_T::config(void) {
  U_if(mspAiseg == nullptr) {
    MY_LOGE("mspAiseg == nullptr");
    return -1;
  }
  //
  int32_t ret = 0;

  LL0("[CAM_HANDLE][config-HalAiseg] Execute config");
  HANDLE_GATE_OUT(kTbKeyExt, kTbMsFun>>1,
      kTbMsFun, "HAL_Aiseg::config", 0, 1);
  ret = mspAiseg->config(mConfigSetting);
  HANDLE_GATE_RET();
  LL1("[CAM_HANDLE][config-HalAiseg] done (%d)", ret);

  return ret;
}

/******************************************************************************
 *
 ******************************************************************************/
template <>
int32_t HandleAiseg_HAL_T::reConfig(HandleAisegReCfg const& rAisegReCfg) {
  U_if(mspAiseg == nullptr) {
    MY_LOGE("mspAiseg == nullptr");
    return -1;
  }
  //
  int32_t ret = 0;

  aiseg_reconfig_info_t aiseg_reconfig_info;
  aiseg_reconfig_info.app_meta = const_cast<IMetadata*>(&rAisegReCfg.appMeta);
  aiseg_reconfig_info.hal_meta = const_cast<IMetadata*>(&rAisegReCfg.halMeta);
  aiseg_reconfig_info.tg_size_w = rAisegReCfg.target_sensor_w;
  aiseg_reconfig_info.tg_size_h = rAisegReCfg.target_sensor_h;
  logMeta(JOB_ID_UNDEF, aiseg_reconfig_info.app_meta, "Aiseg.reConfig-APP");
  logMeta(JOB_ID_UNDEF, aiseg_reconfig_info.hal_meta, "Aiseg.reConfig-HAL");
  LL0("[CAM_HANDLE][reConfig-HalAiseg] Execute reConfig");
  HANDLE_GATE_OUT(kTbKeyExt, kTbMsFun>>1,
      kTbMsFun, "HAL_Aiseg::reConfig", 0, 1);
  ret = mspAiseg->lightweightReconfig(aiseg_reconfig_info);
  HANDLE_GATE_RET();
  LL1("[CAM_HANDLE][reConfig-HalAiseg] done (%d)", ret);

  return ret;
}

/******************************************************************************
 *
 ******************************************************************************/
template <>
int32_t HandleAiseg_HAL_T::passAi3aoBuffer(PassingAi3aData& rData) {
  U_if(mspAiseg == nullptr) {
    MY_LOGE("mspAiseg == nullptr");
    return -1;
  }
  int32_t ret = 0;

  aiseg_process_info_t aiseg_process_info;
  aiseg_process_info.ai3ao_info.ai3ao_buf = rData.mBufVa;
  aiseg_process_info.ai3ao_info.ai3ao_req_id = rData.mReqId;
  aiseg_process_info.ai3ao_info.ai3ao_fd = rData.mImgFd;
  aiseg_process_info.p2_r1_crop.x = rData.mR1Crop.p.x;
  aiseg_process_info.p2_r1_crop.y = rData.mR1Crop.p.y;
  aiseg_process_info.p2_r1_crop.width = rData.mR1Crop.s.w;
  aiseg_process_info.p2_r1_crop.height = rData.mR1Crop.s.h;
  aiseg_process_info.p2_r3_crop.x = rData.mR3Crop.p.x;
  aiseg_process_info.p2_r3_crop.y = rData.mR3Crop.p.y;
  aiseg_process_info.p2_r3_crop.width = rData.mR3Crop.s.w;
  aiseg_process_info.p2_r3_crop.height = rData.mR3Crop.s.h;
  aiseg_process_info.app_meta = rData.mAppMeta;
  aiseg_process_info.hal_meta = rData.mHalMeta;
  logMeta(aiseg_process_info.ai3ao_info.ai3ao_req_id,
    aiseg_process_info.app_meta, "Aiseg.passAi3aoBuffer-APP");
  logMeta(aiseg_process_info.ai3ao_info.ai3ao_req_id,
    aiseg_process_info.hal_meta, "Aiseg.passAi3aoBuffer-HAL");
  HANDLE_GATE_SF_OUT(kTbKeyDef, kTbMsFun_aaa, "HAL_Aiseg::passAi3aoBuffer",
    aiseg_process_info.ai3ao_info.ai3ao_req_id, 1, mSensorID);
  ret = mspAiseg->process(aiseg_process_info);
  HANDLE_GATE_SF_RET();
  LL3("[CAM_HANDLE][passAi3aoBuffer-HalAiseg] done (%d)", ret);

  return ret;
}

/******************************************************************************
 *
 ******************************************************************************/
template <>
int32_t HandleAiseg_HAL_T::queryAi3aoCrop(MRect& crop) {
  U_if(mspAiseg == nullptr) {
    MY_LOGE("mspAiseg == nullptr");
    return -1;
  }
  //
  int32_t ret = 0;
  crop_t ai3aoCrop;
  HANDLE_GATE_OUT(kTbKeyOff, kTbMsReq>>1,
          kTbMsReq, "HAL_Aiseg::queryAi3aoCrop", 0,
          mbTraceDebug);
  ret = mspAiseg->queryAi3aoCrop(ai3aoCrop);
  HANDLE_GATE_RET();
  crop.p.x = ai3aoCrop.x;
  crop.p.y = ai3aoCrop.y;
  crop.s.w = ai3aoCrop.width;
  crop.s.h = ai3aoCrop.height;
  LL3("[CAM_HANDLE][queryAi3aoCrop-HalAiseg] done (%d),"
    " ai3ao crop (%d,%d-%dx%d)",
    ret,
    crop.p.x,
    crop.p.y,
    crop.s.w,
    crop.s.h);

  return ret;
}

/******************************************************************************
 *
 ******************************************************************************/
template <>
int32_t HandleAiseg_HAL_T::start(HandleAisegStartInfo& info) {
  U_if(mspAiseg == nullptr) {
    MY_LOGE("mspAiseg == nullptr");
    return -1;
  }
  //
  int32_t ret = 0;
  aiseg_start_info_t aiseg_start_info;
  aiseg_start_info.app_meta = info.appMeta;
  aiseg_start_info.hal_meta = info.halMeta;
  aiseg_start_info.aiseg_listener = this;
  aiseg_start_info.tg_size_w = info.sensor_w;
  aiseg_start_info.tg_size_h = info.sensor_h;
  logMeta(JOB_ID_UNDEF, aiseg_start_info.app_meta, "Aiseg.start-APP");
  logMeta(JOB_ID_UNDEF, aiseg_start_info.hal_meta, "Aiseg.start-HAL");
  HANDLE_GATE_OUT(kTbKeyExt, kTbMsFun>>1,
      kTbMsFun, "HAL_Aiseg::start", 0, 1);
  ret = mspAiseg->start(aiseg_start_info);
  HANDLE_GATE_RET();
  LL1("[CAM_HANDLE][start-HalAiseg] done (%d)", ret);

  return ret;
}

/******************************************************************************
 *
 ******************************************************************************/
template <>
int32_t HandleAiseg_HAL_T::stop(
    aiseg_stop_info_t& aiseg_stop_info) {
  U_if(mspAiseg == nullptr) {
    MY_LOGE("mspAiseg == nullptr");
    return -1;
  }
  //
  int32_t ret = 0;
  HANDLE_GATE_OUT(kTbKeyExt, kTbMsStopFun>>1,
      kTbMsStopFun, "HAL_Aiseg::stop", 0, 1);
  ret = mspAiseg->stop(aiseg_stop_info);
  HANDLE_GATE_RET();
  return ret;
}

/******************************************************************************
 *
 ******************************************************************************/
template <>
int32_t HandleAiseg_HAL_T::suspend() {
  U_if(mspAiseg == nullptr) {
    MY_LOGE("mspAiseg == nullptr");
    return -1;
  }
  //
  int32_t ret = 0;
  HANDLE_GATE_OUT(kTbKeyExt, kTbMsStopFun>>1,
      kTbMsStopFun, "HAL_Aiseg::suspend", 0, 1);
  ret = mspAiseg->suspend();
  HANDLE_GATE_RET();
  return ret;
}

/******************************************************************************
 *
 ******************************************************************************/
template <>
int32_t HandleAiseg_HAL_T::resume() {
  U_if(mspAiseg == nullptr) {
    MY_LOGE("mspAiseg == nullptr");
    return -1;
  }
  //
  int32_t ret = 0;
  HANDLE_GATE_OUT(kTbKeyExt, kTbMsStopFun>>1,
      kTbMsStopFun, "HAL_Aiseg::resume", 0, 1);
  ret = mspAiseg->resume();
  HANDLE_GATE_RET();
  return ret;
}

};  // namespace camctrl
};  // namespace camsys
};  // namespace NSCam
