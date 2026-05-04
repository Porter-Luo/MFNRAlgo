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
#define LOG_TAG "pd_stat_mgr"

#include <aaa_mgr_common_if.h>
#include <af_assist_mgr_if.h>
#include <pd_stat_mgr.h>

#include <array>
#include <memory>
#include <utility>

#include "mtkcam-interfaces/utils/std/StlUtils.h"

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
template <typename T>
struct INST_T {
  std::once_flag onceFlag;
  std::unique_ptr<T> instance;
};

#define PD_HW_SENSOR_IDX_MAX 8
#define MY_INST_PDHW INST_T<PdStatMgr>
static std::array<MY_INST_PDHW, PD_HW_SENSOR_IDX_MAX> g_Multiton;

PdStatMgr* PdStatMgr::GetInstance(int32_t sensor_index) {
  if (sensor_index >= PD_HW_SENSOR_IDX_MAX || sensor_index < 0) {
    sensor_index = PD_HW_SENSOR_IDX_MAX - 1;
  }

  MY_INST_PDHW& rSingleton = g_Multiton[sensor_index];
  std::call_once(rSingleton.onceFlag, [&] {
    rSingleton.instance = std::make_unique<PdStatMgr>(sensor_index);
  });

  return rSingleton.instance.get();
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
PdStatMgr::PdStatMgr(int32_t sensor_idx) {
  m_sensor_idx = sensor_idx;
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
PdStatMgr::~PdStatMgr() {}

int32_t PdStatMgr::GetResult(int32_t req_id,
                             std::vector<uint8_t>* const output) {
  int32_t ret = 0;

  NSCam::vectorFastResize<uint8_t>(sizeof(af_assist_output_info), *output);
  auto p = reinterpret_cast<struct af_assist_output_info*>(output->data());

  struct af_assist_output_result* result_data = nullptr;
  // IAfAssistMgr::GetInstance(m_sensor_idx).GetResult(req_id, &result_data);
  // struct afasst_cfg_ext test_data;
  af_assist_Unit units[] = {
      {0, &(req_id), sizeof(req_id)}, {1, &(result_data), sizeof(result_data)},
      // {2, &(test_data), sizeof(test_data)},
  };
  af_assist_Group group = {sizeof(units) / sizeof(*units), &units[0]};
  IAfAssistMgr::GetInstance(m_sensor_idx)
      .Process(AFASSIST_GET_RESULT, &group, sizeof(group));

  if (p && result_data) {
    auto afasst_data_t = &p->afasst_data_t;
    afasst_data_t->afasst_data.is_pd_support =
        result_data->is_pd_support;
    afasst_data_t->afasst_data.is_pd_calc = result_data->is_pd_calc;
    memcpy(afasst_data_t->afasst_data.pd_res_pkg, result_data->pd_res_pkg,
           sizeof(struct pd_result_package) * AF_ASSIST_TYPE_NUM);
    afasst_data_t->afasst_data.is_ld_support = result_data->is_ld_support;
    memcpy(&afasst_data_t->afasst_data.ld_result, &result_data->ld_result,
           sizeof(struct ld_result_package));
    p->mdot_result = result_data->pd_res_pkg[0].mdot_res;
    p->pd_reg_size = result_data->pd_reg_size;
    p->p_pd_register = result_data->p_pd_register;
    memcpy(&p->exif_debug_data, &result_data->exif_debug_data,
           sizeof(PD_DEBUG_DATA_T));
    memcpy(&afasst_data_t->afasst_data.exif_debug_info,
           &result_data->exif_debug_info, sizeof(AF_DEBUG_INFO_T));
    memcpy(p->stt_done_list, result_data->stt_done_list,
           sizeof(uint64_t) * STT_BUF_DEPTH);
    p->stt_done_num = result_data->stt_done_num;

    struct mtk_pdp_param& pdp_out = p->pdp_param;
    struct pd_pdp_param_pkg& pdp_in = result_data->pdp_param;
    pdp_out.used_num = pdp_in.used_num;
    for (uint32_t i = 0; i < pdp_in.used_num; i++) {
      pdp_out.vc_feature[i] = pdp_in.vc_feature[i];

      mtk_cam_uapi_meta_mraw_stats_cfg& mraw_meta_o = pdp_out.mraw_meta[i];
      pd_pdp_param& mraw_meta_i = pdp_in.mraw_meta[i];
      mraw_meta_o.plsc_enable = mraw_meta_i.plsc_enable;
      for (uint32_t i = 0; i < 47; i++) {
        mraw_meta_o.plsc_param.plsc_cfg[i] = mraw_meta_i.plsc_param.plsc_cfg[i];
      }
      mraw_meta_o.mqe_enable = mraw_meta_i.mqe_enable;
      mraw_meta_o.mqe_param.mqe_mode = mraw_meta_i.mqe_param.mqe_mode;
      mraw_meta_o.mobc_enable = mraw_meta_i.mobc_enable;
      mraw_meta_o.mobc_param.mobc_offst0 = mraw_meta_i.mobc_param.mobc_offst0;
      mraw_meta_o.mobc_param.mobc_offst1 = mraw_meta_i.mobc_param.mobc_offst1;
      mraw_meta_o.mobc_param.mobc_offst2 = mraw_meta_i.mobc_param.mobc_offst2;
      mraw_meta_o.mobc_param.mobc_offst3 = mraw_meta_i.mobc_param.mobc_offst3;
      mraw_meta_o.mobc_param.mobc_gain0 = mraw_meta_i.mobc_param.mobc_gain0;
      mraw_meta_o.mobc_param.mobc_gain1 = mraw_meta_i.mobc_param.mobc_gain1;
      mraw_meta_o.mobc_param.mobc_gain2 = mraw_meta_i.mobc_param.mobc_gain2;
      mraw_meta_o.mobc_param.mobc_gain3 = mraw_meta_i.mobc_param.mobc_gain3;
      mraw_meta_o.sgg_param.sgg_pgn = mraw_meta_i.sgg_param.sgg_pgn;
      mraw_meta_o.sgg_param.sgg_gmrc_1 = mraw_meta_i.sgg_param.sgg_gmrc_1;
      mraw_meta_o.sgg_param.sgg_gmrc_2 = mraw_meta_i.sgg_param.sgg_gmrc_2;
      mraw_meta_o.mbn_param.mbn_pow = mraw_meta_i.mbn_param.mbn_pow;
      mraw_meta_o.mbn_param.mbn_dir = mraw_meta_i.mbn_param.mbn_dir;
      mraw_meta_o.cpi_param.cpi_th = mraw_meta_i.cpi_param.cpi_th;
      mraw_meta_o.cpi_param.cpi_pow = mraw_meta_i.cpi_param.cpi_pow;
      mraw_meta_o.cpi_param.cpi_dir = mraw_meta_i.cpi_param.cpi_dir;
      mraw_meta_o.mbn_param.mbn_spar_hei = mraw_meta_i.mbn_param.mbn_spar_hei;
      mraw_meta_o.mbn_param.mbn_spar_pow = mraw_meta_i.mbn_param.mbn_spar_pow;
      mraw_meta_o.mbn_param.mbn_spar_fac = mraw_meta_i.mbn_param.mbn_spar_fac;
      mraw_meta_o.mbn_param.mbn_spar_con1 = mraw_meta_i.mbn_param.mbn_spar_con1;
      mraw_meta_o.mbn_param.mbn_spar_con0 = mraw_meta_i.mbn_param.mbn_spar_con0;
      mraw_meta_o.cpi_param.cpi_spar_hei = mraw_meta_i.cpi_param.cpi_spar_hei;
      mraw_meta_o.cpi_param.cpi_spar_pow = mraw_meta_i.cpi_param.cpi_spar_pow;
      mraw_meta_o.cpi_param.cpi_spar_fac = mraw_meta_i.cpi_param.cpi_spar_fac;
      mraw_meta_o.cpi_param.cpi_spar_con1 = mraw_meta_i.cpi_param.cpi_spar_con1;
      mraw_meta_o.cpi_param.cpi_spar_con0 = mraw_meta_i.cpi_param.cpi_spar_con0;
      mraw_meta_o.crop_param.crop_x_start = mraw_meta_i.crop_param.crop_x_start;
      mraw_meta_o.crop_param.crop_x_end = mraw_meta_i.crop_param.crop_x_end;
      mraw_meta_o.crop_param.crop_y_start = mraw_meta_i.crop_param.crop_y_start;
      mraw_meta_o.crop_param.crop_y_end = mraw_meta_i.crop_param.crop_y_end;
      mraw_meta_o.mbn_param.mbn_hei = mraw_meta_i.mbn_param.mbn_hei;
    }
    struct mtk_pde_param& pde_out = p->pde_param;
    struct pd_pde_param_pkg& pde_in = result_data->pde_param;
    if (pde_in.pde_enable) {
      pde_out.pde_enable = pde_in.pde_enable;
      pde_out.pde_param.pdi_max_size = pde_in.pde_param.pdi_max_size;
      pde_out.pde_param.pdo_data_size = pde_in.pde_param.pdo_data_size;
      pde_out.pde_param.pdo_line_num = pde_in.pde_param.pdo_line_num;
      memcpy(pde_out.pdi_tbl, pde_in.pdi_tbl,
             sizeof(uint8_t) * PDI_TBL_MAX_SIZE);
    } else {
      pde_out.pde_enable = 0;
    }
  }

  return ret;
}
