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
#define LOG_TAG "IrMgrAdapt"

#include "aaa/common/mgr_3a_adapter/IrMgrAdapt.h"

#include <memory>
#include <vector>
#include <utility>
#include "mtkcam-interfaces/utils/debug/Properties.h"
#include "mtkcam-interfaces/utils/std/ULog.h"
CAM_ULOG_DECLARE_MODULE_ID(MOD_PHASED_OUT);
#define MY_LOGE(fmt, arg...) CAM_ULOGME("[%s] " fmt, __FUNCTION__, ##arg)

int32_t IrMgrAdapt::Init(const mtk_3a_init& init,
                         const Mgr3AParam& mgr_param,
                         mtk::hal3a::mgr3a::IrInfo* const info_out) {
  auto& idx = mgr_param.comm->sensor_idx;
  auto& init_out = info_out->ir_init;
  init_out.ir_supported = init.is_ircut_support;
  init_out.mock_mode = init.mock_mode;

  IIrMgr::getInstance().Init(idx, init_out);

  return 0;
}

int32_t IrMgrAdapt::Config(const mtk_3a_config& config,
                           const Mgr3AParam& mgr_param,
                           mtk::hal3a::mgr3a::IrInfo* const info_out) {
  auto& idx = mgr_param.comm->sensor_idx;
  auto& config_out = info_out->ir_config;

  IIrMgr::getInstance().Config(idx, config_out);

  return 0;
}

int32_t IrMgrAdapt::Start(const mtk_3a_start& start,
                          const Mgr3AParam& mgr_param,
                          mtk::hal3a::mgr3a::IrInfo* const info_out) {
  auto& idx = mgr_param.comm->sensor_idx;
  auto& start_out = info_out->ir_start;

  IIrMgr::getInstance().Start(idx, start_out);

  return 0;
}

int32_t IrMgrAdapt::SetParams(const mtk_3a_param& param,
                              const Mgr3AParam& mgr_param,
                              mtk::hal3a::mgr3a::IrInfo* const info_out) {
  auto& idx = mgr_param.comm->sensor_idx;
  auto& input_out = info_out->ir_input;

  mgr_param._3a_output->ir.ReLoadInfo();

  IIrMgr::getInstance().SetParam(idx, input_out);

  return 0;
}

int32_t IrMgrAdapt::Calculate(const mtk_3a_request& request,
                              const Mgr3AParam& mgr_param,
                              mtk::hal3a::mgr3a::IrInfo* const info_out) {
  auto& idx = mgr_param.comm->sensor_idx;
  auto& calc_out = info_out->ir_calc;

  uint64_t id = 0;
  ae_output_ctrl::Value ae_out = {};
  auto ret = mgr_param._3a_output->ae.ReadLast(id, ae_out);
  if (ret != 0) {
    MY_LOGE("[%s:%d] Fail to get AE last data!", __FUNCTION__, __LINE__);
    return 0;
  }
  auto ae_info = reinterpret_cast<const ae_output_info*>(ae_out.sp_vec->data());

  calc_out.ir_algo_input_info.uiCurrGain[0] =
                              ae_info->sensor_param.u4Sensitivity;
  calc_out.ir_algo_input_info.uiCurrGain[1] =
                              ae_info->sensor_param.u4Sensitivity;
  calc_out.ir_algo_input_info.uiCurrGain[2] =
                              ae_info->sensor_param.u4Sensitivity;
  calc_out.ir_algo_input_info.uiCurrGain[3] =
                              ae_info->sensor_param.u4Sensitivity;

  IIrMgr::getInstance().DoCalculation(idx, calc_out);

  return 0;
}

int32_t IrMgrAdapt::GetInfo(const Mgr3AParam& mgr_param,
                            const mtk_result_event& mgr_event,
                                  ir_output_ctrl* const out) {
  auto& idx = mgr_param.comm->sensor_idx;
  auto& dev = mgr_param.comm->sensor_static_info_array.at(idx).dev_id;

  if (mgr_event.is_first_n_frame_enq) {
    uint64_t req_id = mgr_event.first_n_frame_enq_id;
    ir_output_ctrl::Key key_t = {};
    ir_output_ctrl::Value val_t = {};
    out->ReadFromTemp(key_t, val_t);

    auto uniq_ptr = std::make_unique<std::vector<uint8_t>>(*val_t.sp_vec);
    ir_output_ctrl::Key key = { .enq_id = std::nullopt,
                                 .uniq_id = req_id, .is_final = true };
    out->Write(key, std::move(uniq_ptr));

    return 0;
  }

  auto& req_id = mgr_param.request_id;
  auto uniq_ptr = std::make_unique<std::vector<uint8_t>>();
  IIrMgr::getInstance().GetInfo(idx, uniq_ptr.get());
  bool is_final = mgr_param.update_partial_result ? false : true;
  ir_output_ctrl::Key key = { .enq_id = std::nullopt,
                              .uniq_id = req_id, .is_final = is_final };
  out->Write(key, std::move(uniq_ptr));

  return 0;
}

int32_t IrMgrAdapt::Stop(const mtk_3a_stop& stop,
                         const Mgr3AParam& mgr_param,
                         mtk::hal3a::mgr3a::IrInfo* const info_out) {
  auto& idx = mgr_param.comm->sensor_idx;

  IIrMgr::getInstance().Stop(idx);
  ir_output_ctrl& output_ctrl = mgr_param._3a_output->ir;
  output_ctrl.clearQueue();

  return 0;
}

int32_t IrMgrAdapt::Uninit(const mtk_3a_uninit& uninit,
                           const Mgr3AParam& mgr_param,
                           mtk::hal3a::mgr3a::IrInfo* const info_out) {
  auto& idx = mgr_param.comm->sensor_idx;

  IIrMgr::getInstance().Uninit(idx);

  return 0;
}
