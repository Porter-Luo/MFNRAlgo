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
#define LOG_TAG "AeMgrAdaptCustom"

#include <vector>
#include "mgr_3a_adapter/AeMgrAdapt.h"
#include "mtkcam-custom/aaa/aaa/aaahal/aaa_hal_custom.h"

CAM_ULOG_DECLARE_MODULE_ID(MOD_AE_BASIC);
/******************************************************************************
 *
 ******************************************************************************/
#define MY_LOG(AELogLevel, loglevel, ...) \
  do {                                    \
    if (AELogLevel & loglevel) {          \
      MY_LOGD(__VA_ARGS__);               \
    }                                     \
  } while (0)

#define MY_LOGV(fmt, arg...) CAM_ULOGMV("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGD(fmt, arg...) CAM_ULOGMD("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGI(fmt, arg...) CAM_ULOGMI("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGW(fmt, arg...) CAM_ULOGMW("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGE(fmt, arg...) CAM_ULOGME("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGA(fmt, arg...) CAM_ULOGMA("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGF(fmt, arg...) CAM_ULOGMF("[%s] " fmt, __FUNCTION__, ##arg)
//
#define MY_LOGV_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      MY_LOGV(__VA_ARGS__);   \
    }                         \
  } while (0)
#define MY_LOGD_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      MY_LOGD(__VA_ARGS__);   \
    }                         \
  } while (0)
#define MY_LOGI_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      MY_LOGI(__VA_ARGS__);   \
    }                         \
  } while (0)
#define MY_LOGW_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      MY_LOGW(__VA_ARGS__);   \
    }                         \
  } while (0)
#define MY_LOGE_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      MY_LOGE(__VA_ARGS__);   \
    }                         \
  } while (0)
#define MY_LOGA_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      MY_LOGA(__VA_ARGS__);   \
    }                         \
  } while (0)
#define MY_LOGF_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      MY_LOGF(__VA_ARGS__);   \
    }                         \
  } while (0)

int32_t AeMgrAdapt::SetCusInitParam(const mtk_3a_init& init,
                                    const Mgr3AParam& mgr_param) {
  auto& idx = mgr_param.comm->sensor_idx;
  External_inputInfo* ptr = nullptr;

  if (ICustomAeFlow::getInstance(idx) != NULL) {
    ICustomAeFlow::getInstance(idx)->CUS_AE_Flow_Ctrl(
                                     AE_CUS_FLOW_CTRL_GET_EXT_INPUT,
                                     nullptr, nullptr,
                                     reinterpret_cast<void**>(&ptr), nullptr);

    // demo code
    // ptr->test = 100;

    ICustomAeFlow::getInstance(idx)->CUS_AE_Flow_Ctrl(
                                      AE_CUS_FLOW_ADAPTCTRL_INIT,
                                      nullptr, nullptr,
                                      nullptr, nullptr);
  } else {
    MY_LOGE("ICustomAeFlow::getInstance(idx) failed\n");
  }

  return 0;
}

int32_t AeMgrAdapt::SetCusPerframeParam(const mtk_3a_param& param,
                                        const Mgr3AParam& mgr_param) {
  auto& idx = mgr_param.comm->sensor_idx;
  mtk_3a_param_custom* pParam_custom =
    reinterpret_cast<mtk_3a_param_custom*>(param.p_3a_param_custom);
  External_inputInfo* ptr = nullptr;

  // TODO(MTK): how to transmit custom members to here

  if (ICustomAeFlow::getInstance(idx) != NULL) {
    ICustomAeFlow::getInstance(idx)->CUS_AE_Flow_Ctrl(
                                        AE_CUS_FLOW_CTRL_GET_EXT_INPUT,
                                        nullptr, nullptr,
                                       reinterpret_cast<void**>(&ptr), nullptr);
    ptr->u4ExtHdrRatio = param.ae_hdr_ratio;
    ptr->fEVCompStep = param.ae_exp_step;
  } else {
    MY_LOGE("ICustomAeFlow::getInstance(idx) failed\n");
  }

  return 0;
}

int32_t AeMgrAdapt::SetCusInitSettingParam(const mtk_3a_config& config,
                                           const Mgr3AParam& mgr_param) {
  auto& idx = mgr_param.comm->sensor_idx;
  External_inputInfo* ptr = nullptr;

  if (ICustomAeFlow::getInstance(idx) != NULL) {
    ICustomAeFlow::getInstance(idx)->CUS_AE_Flow_Ctrl(
                                      AE_CUS_FLOW_CTRL_GET_EXT_INPUT,
                                      nullptr, nullptr,
                                      reinterpret_cast<void**>(&ptr), nullptr);

    // demo code
    // ptr->test = 100;

    ICustomAeFlow::getInstance(idx)->CUS_AE_Flow_Ctrl(
                                      AE_CUS_FLOW_ADAPTCTRL_GETINITSETTING,
                                      nullptr, nullptr,
                                      nullptr, nullptr);
  } else {
    MY_LOGE("ICustomAeFlow::getInstance(idx) failed\n");
  }

  return 0;
}

int32_t AeMgrAdapt::SetCusStartParam(const mtk_3a_config& config,
                                     const Mgr3AParam& mgr_param) {
  auto& idx = mgr_param.comm->sensor_idx;
  External_inputInfo* ptr = nullptr;

  if (ICustomAeFlow::getInstance(idx) != NULL) {
    ICustomAeFlow::getInstance(idx)->CUS_AE_Flow_Ctrl(
                                      AE_CUS_FLOW_CTRL_GET_EXT_INPUT,
                                      nullptr, nullptr,
                                      reinterpret_cast<void**>(&ptr), nullptr);

    // demo code
    // ptr->test = 100;

    ICustomAeFlow::getInstance(idx)->CUS_AE_Flow_Ctrl(
                                      AE_CUS_FLOW_ADAPTCTRL_START,
                                      nullptr, nullptr,
                                      nullptr, nullptr);
  } else {
    MY_LOGE("ICustomAeFlow::getInstance(idx) failed\n");
  }

  return 0;
}

int32_t AeMgrAdapt::SetCusRequest(const mtk_3a_request& request,
                                  const Mgr3AParam& mgr_param) {
  auto& idx = mgr_param.comm->sensor_idx;
  External_inputInfo* ptr = nullptr;

  if (ICustomAeFlow::getInstance(idx) != NULL) {
    ICustomAeFlow::getInstance(idx)->CUS_AE_Flow_Ctrl(
                                      AE_CUS_FLOW_CTRL_GET_EXT_INPUT,
                                      nullptr, nullptr,
                                      reinterpret_cast<void**>(&ptr), nullptr);
    // demo code
    // ptr->test = 100;
    if (request.scenario == mtk::hal3a::kCaptureP1)
      ptr->is_capture = true;
    else
      ptr->is_capture = false;
  } else {
    MY_LOGE("ICustomAeFlow::getInstance(idx) failed\n");
  }

  return 0;
}

int32_t AeMgrAdapt::GetCusResult(const Mgr3AParam& mgr_param,
                                 std::vector<uint8_t>* const ae_output) {
  auto& idx = mgr_param.comm->sensor_idx;
  External_outputInfo* ptr = nullptr;
  ae_output->resize(sizeof(ae_output_info));
  auto p = reinterpret_cast<ae_output_info*>(ae_output->data());

  if (ICustomAeFlow::getInstance(idx) != NULL) {
    ICustomAeFlow::getInstance(idx)->CUS_AE_Flow_Ctrl(
                                    AE_CUS_FLOW_ADAPTCTRL_GETRESULT,
                                    nullptr, nullptr,
                                    reinterpret_cast<void**>(&ptr), nullptr);
    // TODO(MTK): data transmission between
    // External_outputInfo and ae_output->ae_output_info_custom
  } else {
    MY_LOGE("ICustomAeFlow::getInstance(idx) failed\n");
  }
  return 0;
}

int32_t AeMgrAdapt::SetCusStopParam(const mtk_3a_stop& stop,
                                    const Mgr3AParam& mgr_param) {
  auto& idx = mgr_param.comm->sensor_idx;

  if (ICustomAeFlow::getInstance(idx) != NULL) {
    ICustomAeFlow::getInstance(idx)->CUS_AE_Flow_Ctrl(
                                      AE_CUS_FLOW_ADAPTCTRL_STOP,
                                      nullptr, nullptr,
                                      nullptr, nullptr);
  } else {
    MY_LOGE("ICustomAeFlow::getInstance(idx) failed\n");
  }

  return 0;
}

int32_t AeMgrAdapt::SetCusUninitParam(const mtk_3a_uninit& uninit,
                                      const Mgr3AParam& mgr_param) {
  auto& idx = mgr_param.comm->sensor_idx;

  if (ICustomAeFlow::getInstance(idx) != NULL) {
    ICustomAeFlow::getInstance(idx)->CUS_AE_Flow_Ctrl(
                                      AE_CUS_FLOW_ADAPTCTRL_UNINIT,
                                      nullptr, nullptr,
                                      nullptr, nullptr);
  } else {
    MY_LOGE("ICustomAeFlow::getInstance(idx) failed\n");
  }

  return 0;
}

int32_t AeMgrAdapt::SetCusPauseParam(const Mgr3AParam& mgr_param) {
  auto& idx = mgr_param.comm->sensor_idx;

  if (ICustomAeFlow::getInstance(idx) != NULL) {
    ICustomAeFlow::getInstance(idx)->CUS_AE_Flow_Ctrl(
                                      AE_CUS_FLOW_ADAPTCTRL_PAUSE,
                                      nullptr, nullptr,
                                      nullptr, nullptr);
  } else {
    MY_LOGE("ICustomAeFlow::getInstance(idx) failed\n");
  }

  return 0;
}

int32_t AeMgrAdapt::SetCusResumeParam(const Mgr3AParam& mgr_param) {
  auto& idx = mgr_param.comm->sensor_idx;

  if (ICustomAeFlow::getInstance(idx) != NULL) {
    ICustomAeFlow::getInstance(idx)->CUS_AE_Flow_Ctrl(
                                      AE_CUS_FLOW_ADAPTCTRL_RESUME,
                                      nullptr, nullptr,
                                      nullptr, nullptr);
  } else {
    MY_LOGE("ICustomAeFlow::getInstance(idx) failed\n");
  }

  return 0;
}
