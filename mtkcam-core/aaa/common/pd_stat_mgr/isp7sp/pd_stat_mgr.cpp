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
#define LOG_TAG "af_assist"

#include <aaa_mgr_common_if.h>
#include <af_assist_mgr_if.h>
#include <pd_stat_mgr.h>

#include <array>
#include <memory>
#include <utility>

#include "mtkcam-interfaces/utils/std/StlUtils.h"
#include "mtkcam-interfaces/utils/std/ULog.h"

CAM_ULOG_DECLARE_MODULE_ID(MOD_PDAF_BASIC);
/******************************************************************************
 *
 ******************************************************************************/
#define MY_LOGV(fmt, arg...) CAM_ULOGMV("{RES} " fmt, ##arg)
#define MY_LOGD(fmt, arg...) CAM_ULOGMD("{RES} " fmt, ##arg)
#define MY_LOGI(fmt, arg...) CAM_ULOGMI("{RES} " fmt, ##arg)
#define MY_LOGW(fmt, arg...) CAM_ULOGMW("{RES} " fmt, ##arg)
#define MY_LOGE(fmt, arg...) CAM_ULOGME("{RES} " fmt, ##arg)
#define MY_LOGA(fmt, arg...) CAM_ULOGMA("{RES} " fmt, ##arg)
#define MY_LOGF(fmt, arg...) CAM_ULOGMF("{RES} " fmt, ##arg)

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

int32_t PdStatMgr::GetResult(uint64_t req_id,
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
    std::lock_guard<std::mutex> autoLock(result_data->lock);
    memcpy(&p->exif_debug_data, &result_data->exif_debug_data,
           sizeof(PD_DEBUG_DATA_T));
    memcpy(p->stt_done_list, result_data->stt_done_list,
           sizeof(uint64_t) * STT_BUF_DEPTH);
    p->stt_done_num = result_data->stt_done_num;
    p->mdot_result = result_data->pd_res_pkg[0].mdot_res;
    p->pd_reg_size = result_data->pd_reg_size;
    p->p_pd_register = result_data->p_pd_register;
    p->pd_dbg_info = result_data->pd_dbg_info;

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
      mraw_meta_o.lm_enable = mraw_meta_i.lm_enable;
      mraw_meta_o.lm_param.lm_mode_ctrl = mraw_meta_i.lm_param.lm_mode_ctrl;
      mraw_meta_o.dbg_enable = 0;
    }
    struct mtk_pde_param& pde_out = p->pde_param;
    struct pd_pde_param_pkg& pde_in = result_data->pde_param;
    if (pde_in.pde_enable || pde_in.pde_param.pdi_max_size > 0) {
      pde_out.pde_enable = pde_in.pde_enable;
      pde_out.pde_param.pdi_max_size = pde_in.pde_param.pdi_max_size;
      pde_out.pde_param.pdo_data_size = pde_in.pde_param.pdo_data_size;
      pde_out.pde_param.pdo_line_num = pde_in.pde_param.pdo_line_num;
      memcpy(pde_out.pdi_tbl, pde_in.pdi_tbl,
             sizeof(uint8_t) * PDI_TBL_MAX_SIZE);
    } else {
      pde_out.pde_enable = 0;
    }

    if ((result_data->is_pd_support && result_data->is_pd_calc) ||
        (result_data->pdp_param.used_num > 0)) {
      for (uint32_t i = 0; i < AF_ASSIST_TYPE_NUM; i++) {
        uint32_t pdp_log_dump = 0;
        if (result_data->pdp_param.used_num > 0 && i == AF_ASSIST_TYPE_CV) {
          pdp_log_dump = 1;
        }
        if (result_data->pd_res_pkg[i].algo_type != 0 || pdp_log_dump != 0) {
          struct pd_result_package& pd_res_pkg = result_data->pd_res_pkg[i];

          if (pdp_log_dump) {
            uint32_t pdp_used_num = result_data->pdp_param.used_num;

            if (pdp_used_num == 1) {
              pd_pdp_param& pdp_0 = result_data->pdp_param.mraw_meta[0];
              struct pd_flexible_roi_result& roi_res_0 =
                  pd_res_pkg.roi_result[0];
              struct pd_flexible_roi_result& roi_res_1 =
                  pd_res_pkg.roi_result[1];
              struct pd_flexible_roi_result& roi_res_2 =
                  pd_res_pkg.roi_result[2];
              struct pd_flexible_roi_result& roi_res_3 =
                  pd_res_pkg.roi_result[3];
              struct pd_flexible_roi_result& roi_res_4 =
                  pd_res_pkg.roi_result[4];
              struct pd_flexible_roi_result& roi_res_5 =
                  pd_res_pkg.roi_result[5];
              struct pd_flexible_roi_result& roi_res_6 =
                  pd_res_pkg.roi_result[6];
              struct pd_flexible_roi_result& roi_res_7 =
                  pd_res_pkg.roi_result[7];
              struct pd_flexible_roi_result& roi_res_8 =
                  pd_res_pkg.roi_result[8];
              struct pd_flexible_roi_result& roi_res_9 =
                  pd_res_pkg.roi_result[9];

              MY_LOGD(
                  "[%s] dev:%d #(%lx) num_pdp:1 "
                  "VC:%d(%d/%d/%d/%d/%d/%d/%d/%d/%d) "
                  "#(%d, %d) algo_type:%d valid:%d calc:%d "
                  "num_result:%d "
                  "(%d/%d/%d/%d/%d/%d/%d/%d/%d/%" PRId64
                  ") "
                  "(%d/%d/%d/%d/%d/%d/%d/%d/%d/%" PRId64
                  ") "
                  "(%d/%d/%d/%d/%d/%d/%d/%d/%d/%" PRId64
                  ") "
                  "(%d/%d/%d/%d/%d/%d/%d/%d/%d/%" PRId64
                  ") "
                  "(%d/%d/%d/%d/%d/%d/%d/%d/%d/%" PRId64
                  ") "
                  "(%d/%d/%d/%d/%d/%d/%d/%d/%d/%" PRId64
                  ") "
                  "(%d/%d/%d/%d/%d/%d/%d/%d/%d/%" PRId64
                  ") "
                  "(%d/%d/%d/%d/%d/%d/%d/%d/%d/%" PRId64
                  ") "
                  "(%d/%d/%d/%d/%d/%d/%d/%d/%d/%" PRId64
                  ") "
                  "(%d/%d/%d/%d/%d/%d/%d/%d/%d/%" PRId64 ") ",
                  __FUNCTION__, m_sensor_idx, req_id,
                  result_data->pdp_param.vc_feature[0], pdp_0.mbn_param.mbn_dir,
                  pdp_0.mbn_param.mbn_pow, pdp_0.mbn_param.mbn_spar_pow,
                  pdp_0.mbn_param.mbn_spar_hei, pdp_0.mbn_param.mbn_spar_con0,
                  pdp_0.mbn_param.mbn_spar_con1, pdp_0.crop_param.crop_x_end,
                  pdp_0.crop_param.crop_y_end, pdp_0.mqe_param.mqe_mode,
                  pd_res_pkg.magic_number, pd_res_pkg.data_number,
                  pd_res_pkg.algo_type, pd_res_pkg.data_valid,
                  result_data->is_pd_calc, pd_res_pkg.roi_number,
                  roi_res_0.roi_info.type, roi_res_0.roi_info.roi_id,
                  roi_res_0.roi_info.roi.x, roi_res_0.roi_info.roi.y,
                  roi_res_0.roi_info.roi.width, roi_res_0.roi_info.roi.height,
                  roi_res_0.cur_focus_pos, roi_res_0.targ_focus_pos,
                  roi_res_0.confidence, roi_res_0.phase_difference,
                  roi_res_1.roi_info.type, roi_res_1.roi_info.roi_id,
                  roi_res_1.roi_info.roi.x, roi_res_1.roi_info.roi.y,
                  roi_res_1.roi_info.roi.width, roi_res_1.roi_info.roi.height,
                  roi_res_1.cur_focus_pos, roi_res_1.targ_focus_pos,
                  roi_res_1.confidence, roi_res_1.phase_difference,
                  roi_res_2.roi_info.type, roi_res_2.roi_info.roi_id,
                  roi_res_2.roi_info.roi.x, roi_res_2.roi_info.roi.y,
                  roi_res_2.roi_info.roi.width, roi_res_2.roi_info.roi.height,
                  roi_res_2.cur_focus_pos, roi_res_2.targ_focus_pos,
                  roi_res_2.confidence, roi_res_2.phase_difference,
                  roi_res_3.roi_info.type, roi_res_3.roi_info.roi_id,
                  roi_res_3.roi_info.roi.x, roi_res_3.roi_info.roi.y,
                  roi_res_3.roi_info.roi.width, roi_res_3.roi_info.roi.height,
                  roi_res_3.cur_focus_pos, roi_res_3.targ_focus_pos,
                  roi_res_3.confidence, roi_res_3.phase_difference,
                  roi_res_4.roi_info.type, roi_res_4.roi_info.roi_id,
                  roi_res_4.roi_info.roi.x, roi_res_4.roi_info.roi.y,
                  roi_res_4.roi_info.roi.width, roi_res_4.roi_info.roi.height,
                  roi_res_4.cur_focus_pos, roi_res_4.targ_focus_pos,
                  roi_res_4.confidence, roi_res_4.phase_difference,
                  roi_res_5.roi_info.type, roi_res_5.roi_info.roi_id,
                  roi_res_5.roi_info.roi.x, roi_res_5.roi_info.roi.y,
                  roi_res_5.roi_info.roi.width, roi_res_5.roi_info.roi.height,
                  roi_res_5.cur_focus_pos, roi_res_5.targ_focus_pos,
                  roi_res_5.confidence, roi_res_5.phase_difference,
                  roi_res_6.roi_info.type, roi_res_6.roi_info.roi_id,
                  roi_res_6.roi_info.roi.x, roi_res_6.roi_info.roi.y,
                  roi_res_6.roi_info.roi.width, roi_res_6.roi_info.roi.height,
                  roi_res_6.cur_focus_pos, roi_res_6.targ_focus_pos,
                  roi_res_6.confidence, roi_res_6.phase_difference,
                  roi_res_7.roi_info.type, roi_res_7.roi_info.roi_id,
                  roi_res_7.roi_info.roi.x, roi_res_7.roi_info.roi.y,
                  roi_res_7.roi_info.roi.width, roi_res_7.roi_info.roi.height,
                  roi_res_7.cur_focus_pos, roi_res_7.targ_focus_pos,
                  roi_res_7.confidence, roi_res_7.phase_difference,
                  roi_res_8.roi_info.type, roi_res_8.roi_info.roi_id,
                  roi_res_8.roi_info.roi.x, roi_res_8.roi_info.roi.y,
                  roi_res_8.roi_info.roi.width, roi_res_8.roi_info.roi.height,
                  roi_res_8.cur_focus_pos, roi_res_8.targ_focus_pos,
                  roi_res_8.confidence, roi_res_8.phase_difference,
                  roi_res_9.roi_info.type, roi_res_9.roi_info.roi_id,
                  roi_res_9.roi_info.roi.x, roi_res_9.roi_info.roi.y,
                  roi_res_9.roi_info.roi.width, roi_res_9.roi_info.roi.height,
                  roi_res_9.cur_focus_pos, roi_res_9.targ_focus_pos,
                  roi_res_9.confidence, roi_res_9.phase_difference);
            } else {
              pd_pdp_param& pdp_0 = result_data->pdp_param.mraw_meta[0];
              pd_pdp_param& pdp_1 = result_data->pdp_param.mraw_meta[1];
              struct pd_flexible_roi_result& roi_res_0 =
                  pd_res_pkg.roi_result[0];
              struct pd_flexible_roi_result& roi_res_1 =
                  pd_res_pkg.roi_result[1];
              struct pd_flexible_roi_result& roi_res_2 =
                  pd_res_pkg.roi_result[2];
              struct pd_flexible_roi_result& roi_res_3 =
                  pd_res_pkg.roi_result[3];
              struct pd_flexible_roi_result& roi_res_4 =
                  pd_res_pkg.roi_result[4];
              struct pd_flexible_roi_result& roi_res_5 =
                  pd_res_pkg.roi_result[5];
              struct pd_flexible_roi_result& roi_res_6 =
                  pd_res_pkg.roi_result[6];
              struct pd_flexible_roi_result& roi_res_7 =
                  pd_res_pkg.roi_result[7];
              struct pd_flexible_roi_result& roi_res_8 =
                  pd_res_pkg.roi_result[8];
              struct pd_flexible_roi_result& roi_res_9 =
                  pd_res_pkg.roi_result[9];

              MY_LOGD(
                  "[%s] dev:%d #(%lx) num_pdp:%d "
                  "VC:%d(%d/%d/%d/%d/%d/%d/%d/%d/%d) "
                  "VC:%d(%d/%d/%d/%d/%d/%d/%d/%d/%d) #(%d, %d) algo_type:%d "
                  "valid:%d calc:%d num_result:%d "
                  "(%d/%d/%d/%d/%d/%d/%d/%d/%d/%" PRId64
                  ") "
                  "(%d/%d/%d/%d/%d/%d/%d/%d/%d/%" PRId64
                  ") "
                  "(%d/%d/%d/%d/%d/%d/%d/%d/%d/%" PRId64
                  ") "
                  "(%d/%d/%d/%d/%d/%d/%d/%d/%d/%" PRId64
                  ") "
                  "(%d/%d/%d/%d/%d/%d/%d/%d/%d/%" PRId64
                  ") "
                  "(%d/%d/%d/%d/%d/%d/%d/%d/%d/%" PRId64
                  ") "
                  "(%d/%d/%d/%d/%d/%d/%d/%d/%d/%" PRId64
                  ") "
                  "(%d/%d/%d/%d/%d/%d/%d/%d/%d/%" PRId64
                  ") "
                  "(%d/%d/%d/%d/%d/%d/%d/%d/%d/%" PRId64
                  ") "
                  "(%d/%d/%d/%d/%d/%d/%d/%d/%d/%" PRId64 ") ",
                  __FUNCTION__, m_sensor_idx, req_id, pdp_used_num,
                  result_data->pdp_param.vc_feature[0], pdp_0.mbn_param.mbn_dir,
                  pdp_0.mbn_param.mbn_pow, pdp_0.mbn_param.mbn_spar_pow,
                  pdp_0.mbn_param.mbn_spar_hei, pdp_0.mbn_param.mbn_spar_con0,
                  pdp_0.mbn_param.mbn_spar_con1, pdp_0.crop_param.crop_x_end,
                  pdp_0.crop_param.crop_y_end, pdp_0.mqe_param.mqe_mode,
                  result_data->pdp_param.vc_feature[1], pdp_1.mbn_param.mbn_dir,
                  pdp_1.mbn_param.mbn_pow, pdp_1.mbn_param.mbn_spar_pow,
                  pdp_1.mbn_param.mbn_spar_hei, pdp_1.mbn_param.mbn_spar_con0,
                  pdp_1.mbn_param.mbn_spar_con1, pdp_1.crop_param.crop_x_end,
                  pdp_1.crop_param.crop_y_end, pdp_1.mqe_param.mqe_mode,
                  pd_res_pkg.magic_number, pd_res_pkg.data_number,
                  pd_res_pkg.algo_type, pd_res_pkg.data_valid,
                  result_data->is_pd_calc, pd_res_pkg.roi_number,
                  roi_res_0.roi_info.type, roi_res_0.roi_info.roi_id,
                  roi_res_0.roi_info.roi.x, roi_res_0.roi_info.roi.y,
                  roi_res_0.roi_info.roi.width, roi_res_0.roi_info.roi.height,
                  roi_res_0.cur_focus_pos, roi_res_0.targ_focus_pos,
                  roi_res_0.confidence, roi_res_0.phase_difference,
                  roi_res_1.roi_info.type, roi_res_1.roi_info.roi_id,
                  roi_res_1.roi_info.roi.x, roi_res_1.roi_info.roi.y,
                  roi_res_1.roi_info.roi.width, roi_res_1.roi_info.roi.height,
                  roi_res_1.cur_focus_pos, roi_res_1.targ_focus_pos,
                  roi_res_1.confidence, roi_res_1.phase_difference,
                  roi_res_2.roi_info.type, roi_res_2.roi_info.roi_id,
                  roi_res_2.roi_info.roi.x, roi_res_2.roi_info.roi.y,
                  roi_res_2.roi_info.roi.width, roi_res_2.roi_info.roi.height,
                  roi_res_2.cur_focus_pos, roi_res_2.targ_focus_pos,
                  roi_res_2.confidence, roi_res_2.phase_difference,
                  roi_res_3.roi_info.type, roi_res_3.roi_info.roi_id,
                  roi_res_3.roi_info.roi.x, roi_res_3.roi_info.roi.y,
                  roi_res_3.roi_info.roi.width, roi_res_3.roi_info.roi.height,
                  roi_res_3.cur_focus_pos, roi_res_3.targ_focus_pos,
                  roi_res_3.confidence, roi_res_3.phase_difference,
                  roi_res_4.roi_info.type, roi_res_4.roi_info.roi_id,
                  roi_res_4.roi_info.roi.x, roi_res_4.roi_info.roi.y,
                  roi_res_4.roi_info.roi.width, roi_res_4.roi_info.roi.height,
                  roi_res_4.cur_focus_pos, roi_res_4.targ_focus_pos,
                  roi_res_4.confidence, roi_res_4.phase_difference,
                  roi_res_5.roi_info.type, roi_res_5.roi_info.roi_id,
                  roi_res_5.roi_info.roi.x, roi_res_5.roi_info.roi.y,
                  roi_res_5.roi_info.roi.width, roi_res_5.roi_info.roi.height,
                  roi_res_5.cur_focus_pos, roi_res_5.targ_focus_pos,
                  roi_res_5.confidence, roi_res_5.phase_difference,
                  roi_res_6.roi_info.type, roi_res_6.roi_info.roi_id,
                  roi_res_6.roi_info.roi.x, roi_res_6.roi_info.roi.y,
                  roi_res_6.roi_info.roi.width, roi_res_6.roi_info.roi.height,
                  roi_res_6.cur_focus_pos, roi_res_6.targ_focus_pos,
                  roi_res_6.confidence, roi_res_6.phase_difference,
                  roi_res_7.roi_info.type, roi_res_7.roi_info.roi_id,
                  roi_res_7.roi_info.roi.x, roi_res_7.roi_info.roi.y,
                  roi_res_7.roi_info.roi.width, roi_res_7.roi_info.roi.height,
                  roi_res_7.cur_focus_pos, roi_res_7.targ_focus_pos,
                  roi_res_7.confidence, roi_res_7.phase_difference,
                  roi_res_8.roi_info.type, roi_res_8.roi_info.roi_id,
                  roi_res_8.roi_info.roi.x, roi_res_8.roi_info.roi.y,
                  roi_res_8.roi_info.roi.width, roi_res_8.roi_info.roi.height,
                  roi_res_8.cur_focus_pos, roi_res_8.targ_focus_pos,
                  roi_res_8.confidence, roi_res_8.phase_difference,
                  roi_res_9.roi_info.type, roi_res_9.roi_info.roi_id,
                  roi_res_9.roi_info.roi.x, roi_res_9.roi_info.roi.y,
                  roi_res_9.roi_info.roi.width, roi_res_9.roi_info.roi.height,
                  roi_res_9.cur_focus_pos, roi_res_9.targ_focus_pos,
                  roi_res_9.confidence, roi_res_9.phase_difference);
            }
          } else {
            struct pd_flexible_roi_result& roi_res_0 = pd_res_pkg.roi_result[0];
            struct pd_flexible_roi_result& roi_res_1 = pd_res_pkg.roi_result[1];
            struct pd_flexible_roi_result& roi_res_2 = pd_res_pkg.roi_result[2];
            struct pd_flexible_roi_result& roi_res_3 = pd_res_pkg.roi_result[3];
            struct pd_flexible_roi_result& roi_res_4 = pd_res_pkg.roi_result[4];
            struct pd_flexible_roi_result& roi_res_5 = pd_res_pkg.roi_result[5];
            struct pd_flexible_roi_result& roi_res_6 = pd_res_pkg.roi_result[6];
            struct pd_flexible_roi_result& roi_res_7 = pd_res_pkg.roi_result[7];
            struct pd_flexible_roi_result& roi_res_8 = pd_res_pkg.roi_result[8];
            struct pd_flexible_roi_result& roi_res_9 = pd_res_pkg.roi_result[9];

            MY_LOGD(
                "[%s] dev:%d #(%lx) #(%d, %d) algo_type:%d valid:%d "
                "calc:%d num_result:%d "
                "(%d/%d/%d/%d/%d/%d/%d/%d/%d/%" PRId64
                ") "
                "(%d/%d/%d/%d/%d/%d/%d/%d/%d/%" PRId64
                ") "
                "(%d/%d/%d/%d/%d/%d/%d/%d/%d/%" PRId64
                ") "
                "(%d/%d/%d/%d/%d/%d/%d/%d/%d/%" PRId64
                ") "
                "(%d/%d/%d/%d/%d/%d/%d/%d/%d/%" PRId64
                ") "
                "(%d/%d/%d/%d/%d/%d/%d/%d/%d/%" PRId64
                ") "
                "(%d/%d/%d/%d/%d/%d/%d/%d/%d/%" PRId64
                ") "
                "(%d/%d/%d/%d/%d/%d/%d/%d/%d/%" PRId64
                ") "
                "(%d/%d/%d/%d/%d/%d/%d/%d/%d/%" PRId64
                ") "
                "(%d/%d/%d/%d/%d/%d/%d/%d/%d/%" PRId64 ") ",
                __FUNCTION__, m_sensor_idx, req_id, pd_res_pkg.magic_number,
                pd_res_pkg.data_number, pd_res_pkg.algo_type,
                pd_res_pkg.data_valid, result_data->is_pd_calc,
                pd_res_pkg.roi_number, roi_res_0.roi_info.type,
                roi_res_0.roi_info.roi_id, roi_res_0.roi_info.roi.x,
                roi_res_0.roi_info.roi.y, roi_res_0.roi_info.roi.width,
                roi_res_0.roi_info.roi.height, roi_res_0.cur_focus_pos,
                roi_res_0.targ_focus_pos, roi_res_0.confidence,
                roi_res_0.phase_difference, roi_res_1.roi_info.type,
                roi_res_1.roi_info.roi_id, roi_res_1.roi_info.roi.x,
                roi_res_1.roi_info.roi.y, roi_res_1.roi_info.roi.width,
                roi_res_1.roi_info.roi.height, roi_res_1.cur_focus_pos,
                roi_res_1.targ_focus_pos, roi_res_1.confidence,
                roi_res_1.phase_difference, roi_res_2.roi_info.type,
                roi_res_2.roi_info.roi_id, roi_res_2.roi_info.roi.x,
                roi_res_2.roi_info.roi.y, roi_res_2.roi_info.roi.width,
                roi_res_2.roi_info.roi.height, roi_res_2.cur_focus_pos,
                roi_res_2.targ_focus_pos, roi_res_2.confidence,
                roi_res_2.phase_difference, roi_res_3.roi_info.type,
                roi_res_3.roi_info.roi_id, roi_res_3.roi_info.roi.x,
                roi_res_3.roi_info.roi.y, roi_res_3.roi_info.roi.width,
                roi_res_3.roi_info.roi.height, roi_res_3.cur_focus_pos,
                roi_res_3.targ_focus_pos, roi_res_3.confidence,
                roi_res_3.phase_difference, roi_res_4.roi_info.type,
                roi_res_4.roi_info.roi_id, roi_res_4.roi_info.roi.x,
                roi_res_4.roi_info.roi.y, roi_res_4.roi_info.roi.width,
                roi_res_4.roi_info.roi.height, roi_res_4.cur_focus_pos,
                roi_res_4.targ_focus_pos, roi_res_4.confidence,
                roi_res_4.phase_difference, roi_res_5.roi_info.type,
                roi_res_5.roi_info.roi_id, roi_res_5.roi_info.roi.x,
                roi_res_5.roi_info.roi.y, roi_res_5.roi_info.roi.width,
                roi_res_5.roi_info.roi.height, roi_res_5.cur_focus_pos,
                roi_res_5.targ_focus_pos, roi_res_5.confidence,
                roi_res_5.phase_difference, roi_res_6.roi_info.type,
                roi_res_6.roi_info.roi_id, roi_res_6.roi_info.roi.x,
                roi_res_6.roi_info.roi.y, roi_res_6.roi_info.roi.width,
                roi_res_6.roi_info.roi.height, roi_res_6.cur_focus_pos,
                roi_res_6.targ_focus_pos, roi_res_6.confidence,
                roi_res_6.phase_difference, roi_res_7.roi_info.type,
                roi_res_7.roi_info.roi_id, roi_res_7.roi_info.roi.x,
                roi_res_7.roi_info.roi.y, roi_res_7.roi_info.roi.width,
                roi_res_7.roi_info.roi.height, roi_res_7.cur_focus_pos,
                roi_res_7.targ_focus_pos, roi_res_7.confidence,
                roi_res_7.phase_difference, roi_res_8.roi_info.type,
                roi_res_8.roi_info.roi_id, roi_res_8.roi_info.roi.x,
                roi_res_8.roi_info.roi.y, roi_res_8.roi_info.roi.width,
                roi_res_8.roi_info.roi.height, roi_res_8.cur_focus_pos,
                roi_res_8.targ_focus_pos, roi_res_8.confidence,
                roi_res_8.phase_difference, roi_res_9.roi_info.type,
                roi_res_9.roi_info.roi_id, roi_res_9.roi_info.roi.x,
                roi_res_9.roi_info.roi.y, roi_res_9.roi_info.roi.width,
                roi_res_9.roi_info.roi.height, roi_res_9.cur_focus_pos,
                roi_res_9.targ_focus_pos, roi_res_9.confidence,
                roi_res_9.phase_difference);
          }
        }
      }
    }
  }

  return ret;
}
