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
#define LOG_TAG "SttMgrAdapt"

#include <aaa_hal_private.h>
#include <custom_stt_param_if.h>
#include <aaa/common/mgr_3a_adapter/SttMgrAdapt.h>
#include <mtkcam-interfaces/utils/debug/Properties.h>
#include <mtkcam-interfaces/utils/std/ULog.h>
#include <tuning_mapping/cam_idx_struct_module.h>  // NDD STAGE ENUM

#include <memory>
#include <string>
#include <utility>
#include <vector>

/******************************************************************************
 * MY_LOG
 ******************************************************************************/
CAM_ULOG_DECLARE_MODULE_ID(MOD_STT_BASIC);

#define MY_LOGV(fmt, arg...) CAM_ULOGMV("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGD(fmt, arg...) CAM_ULOGMD("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGI(fmt, arg...) CAM_ULOGMI("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGW(fmt, arg...) CAM_ULOGMW("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGE(fmt, arg...) CAM_ULOGME("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGA(fmt, arg...) CAM_ULOGMA("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGF(fmt, arg...) CAM_ULOGMF("[%s] " fmt, __FUNCTION__, ##arg)
//
#define MY_LOGV_IF(cond, ...) do { if ( (cond) ) {\
                                      MY_LOGV(__VA_ARGS__);\
                                    } }while(0)
#define MY_LOGD_IF(cond, ...) do { if ( (cond) ) {\
                                      MY_LOGD(__VA_ARGS__);\
                                    } }while(0)
#define MY_LOGI_IF(cond, ...) do { if ( (cond) ) {\
                                      MY_LOGI(__VA_ARGS__);\
                                    } }while(0)
#define MY_LOGW_IF(cond, ...) do { if ( (cond) ) {\
                                      MY_LOGW(__VA_ARGS__);\
                                    } }while(0)
#define MY_LOGE_IF(cond, ...) do { if ( (cond) ) {\
                                      MY_LOGE(__VA_ARGS__);\
                                    } }while(0)
#define MY_LOGA_IF(cond, ...) do { if ( (cond) ) {\
                                      MY_LOGA(__VA_ARGS__);\
                                    } }while(0)
#define MY_LOGF_IF(cond, ...) do { if ( (cond) ) {\
                                      MY_LOGF(__VA_ARGS__);\
                                    } }while(0)

int32_t SttMgrAdapt::Init(const mtk_3a_init& init,
                          const Mgr3AParam& mgr_param,
                          SttInfo* const info_out) {
  auto& idx = mgr_param.comm->sensor_idx;
  auto& dev = mgr_param.comm->sensor_static_info_array.at(idx).dev_id;
  auto& init_out = info_out->stt_init;

  stt_output_ctrl_v2* output_ctrl_v2 = &mgr_param._3a_output->stt_v2;
  output_ctrl_v2->CreateWorkingBuf();
  MY_LOGD("Create Ring Buffer cnt: %zu, empty: %d\n",
      output_ctrl_v2->d_.size(), output_ctrl_v2->d_.empty());
  output_ctrl_v2->BufInfo();

  init_out.sensor_dev = dev;
  stt_Unit units[] = {
    {0, &idx, sizeof(idx)},
    {1, &init_out, sizeof(init_out)},
  };
  stt_Group group = {sizeof(units) / sizeof(*units), &units[0]};
  ISttMgr::GetInstance().SendSttCtrl(
      SttCtrl_Init, &group, sizeof(group), NULL, 0);
  return 0;
}

int32_t SttMgrAdapt::LightWeightReConfig(const mtk_3a_config& config,
                        const Mgr3AParam& mgr_param,
                        SttInfo* const info_out) {
  auto& idx = mgr_param.comm->sensor_idx;
  auto& config_out = info_out->stt_config;

  config_out.is_subsample_mode = config.is_subsample_mode;

  stt_Unit units[] = {
    {0, &idx, sizeof(idx)},
    {1, &config_out, sizeof(config_out)},
  };
  stt_Group group = {sizeof(units) / sizeof(*units), &units[0]};
  ISttMgr::GetInstance().SendSttCtrl(
      SttCtrl_LightWeightReConfig, &group, sizeof(group), NULL, 0);
  return 0;
}

int32_t SttMgrAdapt::Config(const mtk_3a_config& config,
                            const Mgr3AParam& mgr_param,
                            SttInfo* const info_out) {
  auto& idx = mgr_param.comm->sensor_idx;
  auto& config_out = info_out->stt_config;
  auto& awb_pre_config = mgr_param.awb.awb_pre_config;

  config_out.aao_numx = awb_pre_config.window_num_x;
  config_out.aao_numy = awb_pre_config.window_num_y;
  config_out.sensor_mode = config.control_config.sensor_mode;
  config_out.bin_width = config.tg_width;
  config_out.bin_height = config.tg_height;
  config_out.is_subsample_mode = config.is_subsample_mode;

  stt_Unit units[] = {
    {0, &idx, sizeof(idx)},
    {1, &config_out, sizeof(config_out)},
  };
  stt_Group group = {sizeof(units) / sizeof(*units), &units[0]};
  ISttMgr::GetInstance().SendSttCtrl(
      SttCtrl_Config, &group, sizeof(group), NULL, 0);
  return 0;
}

int32_t SttMgrAdapt::Start(const mtk_3a_start& start,
                           const Mgr3AParam& mgr_param,
                           SttInfo* const info_out) {
  auto& idx = mgr_param.comm->sensor_idx;
  auto& start_out = info_out->stt_start;

  stt_Unit units[] = {
    {0, &idx, sizeof(idx)},
    {1, &start_out, sizeof(start_out)},
  };
  stt_Group group = {sizeof(units) / sizeof(*units), &units[0]};
  ISttMgr::GetInstance().SendSttCtrl(
      SttCtrl_Start, &group, sizeof(group), NULL, 0);
  return 0;
}

int32_t SttMgrAdapt::SetParams(const mtk_3a_param& param,
                               const Mgr3AParam& mgr_param,
                               SttInfo* const info_out) {
  auto& idx = mgr_param.comm->sensor_idx;
  auto& input_out = info_out->stt_input;

  mgr_param._3a_output->stt.ReLoadInfo();

  uint64_t id = 0;
  awb_output_ctrl::Value awb_out = {};
  auto ret = mgr_param._3a_output->awb.ReadLast(id, awb_out);
  if (ret != 0) {
    MY_LOGE("[%s:%d] Fail to get AWB last data!", __FUNCTION__, __LINE__);
    return 0;
  }
  auto awb_info =
      reinterpret_cast<const awb_output_info*>(awb_out.sp_vec->data());
  input_out.awb_gain_r = awb_info->awb_isp_info.current_awbgain.i4R;
  input_out.awb_gain_g = awb_info->awb_isp_info.current_awbgain.i4G;
  input_out.awb_gain_b = awb_info->awb_isp_info.current_awbgain.i4B;
  input_out.magic_num = param.request_id;
  input_out.hdr_wb_method = awb_info->hdr_wb_method;
  input_out.subsample_sync = param.subsample_sync_info;
  input_out.is_dummy_request = param.is_dummy_request;

  stt_Unit units[] = {
    {0, &idx, sizeof(idx)},
    {1, &input_out, sizeof(input_out)},
  };
  stt_Group group = {sizeof(units) / sizeof(*units), &units[0]};
  ISttMgr::GetInstance().SendSttCtrl(
      SttCtrl_SetParam, &group, sizeof(group), NULL, 0);
  return 0;
}

int32_t SttMgrAdapt::Calculate(const mtk_3a_request& request,
                               const Mgr3AParam& mgr_param,
                               SttInfo* const info_out) {
  auto& idx = mgr_param.comm->sensor_idx;
  auto& calc_out = info_out->stt_calc;

  if (request.stt_buf.buf == nullptr) {
    MY_LOGE("[%s:%d] stt buf is null !", __FUNCTION__, __LINE__);
    return 0;
  }
  if (!request.stt_buf.buf->ae_awb_stats_enabled) {
    MY_LOGE("[%s:%d] aao is not enabled !", __FUNCTION__, __LINE__);
    return 0;
  }

  stt_output_ctrl_v2::Value stt_v2_out = {};
  auto ret = mgr_param._3a_output->stt_v2.GetReleaseBuf(&stt_v2_out);
  if (ret != 0) {
    MY_LOGE("[%s:%d] Fail to get free HLS data!", __FUNCTION__, __LINE__);
    return 0;
  }

  int32_t i = 0;
  int32_t stt_id = request.buf_info.request_id;
  ae_output_ctrl::Key ae_key = {};
  ae_output_ctrl::Value ae_out = {};
  ret = mgr_param._3a_output->ae.ReadByEnQId(stt_id, ae_key, ae_out);
  if (ret != 0) {
    MY_LOGE("[%s] Fail to get AE stt_id(%d) data!", __FUNCTION__, stt_id);
    stt_id = 0;
    // return 0;
  } else {
    auto ae_info =
      reinterpret_cast<const ae_output_info*>(ae_out.sp_vec->data());
    auto p =
      reinterpret_cast<const mtk_cam_uapi_ae_param*>(&ae_info->ae_stat_config);
    uint32_t pixel_hist_count_le =
        sizeof(p->pixel_hist_win_cfg_le) / sizeof(p->pixel_hist_win_cfg_le[0]);
    if (pixel_hist_count_le > MAX_HIST_WIN_CFG) {
      MY_LOGE("[%s:%d] pixel_hist_win_cfg size(%d) over buf max size(%d)!",
        __FUNCTION__, __LINE__, pixel_hist_count_le, MAX_HIST_WIN_CFG);
      return 0;
    } else {
      auto hist_ratio = reinterpret_cast<const AE_AAHO_RATIO_CFG_T*>
          (&ae_info->ae_stat_ratio_config);
      calc_out.hist_count = pixel_hist_count_le;
      calc_out.bin_mode_le = p->pixel_hist_win_cfg_le[0].hist_bin;
      calc_out.bin_mode_se = p->pixel_hist_win_cfg_se[0].hist_bin;
      calc_out.hist_le_se_output_bin = ae_info->hist_le_se_output_bin;
      for (i = 0; i < pixel_hist_count_le; i++) {
        calc_out.hist_start_ratio_x[i] =
          hist_ratio->Le[i].hist_start_ratio_x;
        calc_out.hist_end_ratio_x[i] =
          hist_ratio->Le[i].hist_end_ratio_x;
        calc_out.hist_start_ratio_y[i] =
          hist_ratio->Le[i].hist_start_ratio_y;
        calc_out.hist_end_ratio_y[i] =
          hist_ratio->Le[i].hist_end_ratio_y;
        calc_out.hist_out_mode[i] = p->pixel_hist_win_cfg_le[i].hist_opt;
      }
    }
  }

  auto& aao_buf = request.stt_buf.buf->ae_awb_stats.aao_buf;
  auto& aaho_buf = request.stt_buf.buf->ae_awb_stats.aaho_buf;
  auto& tsfo_buf = request.stt_buf.buf->tsf_stats.tsfo_r1_buf;
  auto& ltmso_buf = request.stt_buf.buf->ltm_stats.ltmso_buf;
  uint32_t awb_qbn = request.stt_buf.buf->ae_awb_stats.awb_qbn_acc;
  uint32_t pipe_width =
      request.stt_buf.buf->pipeline_config.core_data_size.width;
  uint32_t awb_stat_en_status =
      request.stt_buf.buf->ae_awb_stats.awb_stat_en_status;
  calc_out.qbn_acc = awb_qbn;
  calc_out.aao_width = (pipe_width >> awb_qbn);
  calc_out.aao_height =
      request.stt_buf.buf->pipeline_config.core_data_size.height;
  calc_out.ltm_blk_numx = request.stt_buf.buf->ltm_stats.blk_num_x;
  calc_out.ltm_blk_numy = request.stt_buf.buf->ltm_stats.blk_num_y;
  calc_out.paai_map = reinterpret_cast<const void*>(
      &(request.buf_info.aai_map));
  calc_out.pae_info = reinterpret_cast<const mtk_buf_ae_info*>(
      &(request.buf_info.ae_stat_info));
  // awb_stat_en_status: bit 0 is aao enable, bit 1 is multi_exp enable
  calc_out.hdr_mode = ((awb_stat_en_status & 0x2) >> 1);
  // hdr ratio base: ISP6s is 100, ISP7 is 1000
  calc_out.hdr_ratio = calc_out.pae_info->ae_calc_table.full_ratio;
  calc_out.aao_enable = awb_stat_en_status;
  calc_out.aaho_enable = request.stt_buf.buf->ae_awb_stats.ae_stat_en_status;
  calc_out.ltm_enable = request.stt_buf.buf->ltm_stats_enabled;
  calc_out.tsf_enable = request.stt_buf.buf->tsf_stats_enabled;

  STT_STAT_PTR_INPUT stt_stat;
  stt_stat.pAAOAddr = NULL;
  stt_stat.pAAHOAddr1 = NULL;
  stt_stat.pAAHOAddr2 = NULL;
  stt_stat.pAAHOAddr3 = NULL;
  stt_stat.pTSFOAddr  = NULL;
  stt_stat.pLTMSOAddr = NULL;
  stt_stat.pAAOAddr = reinterpret_cast<const void*>(
      reinterpret_cast<intptr_t>(request.stt_buf.buf) + aao_buf.offset);
  // RGBW Mode not support twin
  if (mgr_param.sensor_rgbw_mode == MTK_SENSOR_RGBW_DUAL) {
    stt_stat.pAAHOAddr1 = reinterpret_cast<const void*>(
        reinterpret_cast<intptr_t>(request.stt_buf.buf) + aaho_buf.offset);
  } else {
    switch (request.stt_buf.buf->pipeline_config.num_of_core) {
      case 3:
        stt_stat.pAAHOAddr3 = reinterpret_cast<const void*>(
            reinterpret_cast<intptr_t>(request.stt_buf.buf) + aaho_buf.offset +
            MTK_CAM_UAPI_AAHO_HIST_SIZE * 2);
      case 2:
        stt_stat.pAAHOAddr2 = reinterpret_cast<const void*>(
            reinterpret_cast<intptr_t>(request.stt_buf.buf) + aaho_buf.offset +
            MTK_CAM_UAPI_AAHO_HIST_SIZE);
      case 1:
        stt_stat.pAAHOAddr1 = reinterpret_cast<const void*>(
            reinterpret_cast<intptr_t>(request.stt_buf.buf) + aaho_buf.offset);
        break;
    }
  }
  stt_stat.pTSFOAddr  = reinterpret_cast<const void*>(
      reinterpret_cast<intptr_t>(request.stt_buf.buf) + tsfo_buf.offset);
  stt_stat.pLTMSOAddr = reinterpret_cast<const void*>(
      reinterpret_cast<intptr_t>(request.stt_buf.buf) + ltmso_buf.offset);
  stt_stat.pHLSAddr = reinterpret_cast<void*>(stt_v2_out.buf);

#ifdef STTPLATFORM_ISP7S
  calc_out.aao_enable_w =
      request.stt_buf.buf->ae_awb_stats_w.awb_stat_en_status;
  calc_out.aaho_enable_w =
      request.stt_buf.buf->ae_awb_stats_w.ae_stat_en_status;

  stt_stat.pAAOAddr_w = NULL;
  stt_stat.pAAHOAddr1_w = NULL;
  stt_stat.pAAHOAddr2_w = NULL;
  stt_stat.pAAHOAddr3_w = NULL;
  stt_stat.pLTMSHOAddr = NULL;
  auto& aao_buf_w = request.stt_buf.buf->ae_awb_stats_w.aao_buf;
  auto& aaho_buf_w = request.stt_buf.buf->ae_awb_stats_w.aaho_buf;
  auto& ltmsho_buf = request.stt_buf.buf->ltm_stats.ltmsho_buf;
  stt_stat.pAAOAddr_w = reinterpret_cast<const void*>(
      reinterpret_cast<intptr_t>(request.stt_buf.buf) + aao_buf_w.offset);
  // RGBW Mode not support twin
  if (mgr_param.sensor_rgbw_mode == MTK_SENSOR_RGBW_DUAL) {
    stt_stat.pAAHOAddr1_w = reinterpret_cast<const void*>(
        reinterpret_cast<intptr_t>(request.stt_buf.buf) + aaho_buf_w.offset);
  } else {
    switch (request.stt_buf.buf->pipeline_config.num_of_core) {
      case 3:
        stt_stat.pAAHOAddr3_w = reinterpret_cast<const void*>(
            reinterpret_cast<intptr_t>(request.stt_buf.buf) +
            aaho_buf_w.offset + MTK_CAM_UAPI_AAHO_HIST_SIZE * 2);
      case 2:
        stt_stat.pAAHOAddr2_w = reinterpret_cast<const void*>(
            reinterpret_cast<intptr_t>(request.stt_buf.buf) +
            aaho_buf_w.offset + MTK_CAM_UAPI_AAHO_HIST_SIZE);
      case 1:
        stt_stat.pAAHOAddr1_w = reinterpret_cast<const void*>(
            reinterpret_cast<intptr_t>(request.stt_buf.buf) +
            aaho_buf_w.offset);
        break;
    }
  }
  stt_stat.pLTMSHOAddr = reinterpret_cast<const void*>(
      reinterpret_cast<intptr_t>(request.stt_buf.buf) + ltmsho_buf.offset);

  stt_stat.u4AAOBufSize_w = aao_buf_w.size;
  stt_stat.u4AAHOBufSize_w = aaho_buf_w.size;
  stt_stat.u4LTMSHOBufSize = ltmsho_buf.size;
#endif

  stt_stat.bIsReliable = request.buf_info.is_reliable;
  stt_stat.u8HwTimeStamp = request.buf_info.sof_timestamp;
  stt_stat.u8DriverFrameId = request.buf_info.driver_frame_id;
  stt_stat.u4HwMagicNum = request.buf_info.request_id;
  stt_stat.u4FlashState = request.buf_info.flash_state;
  stt_stat.u4AAOBufSize = aao_buf.size;
  stt_stat.u4AAHOBufSize = aaho_buf.size;
  stt_stat.u4TSFOBufSize = tsfo_buf.size;
  stt_stat.u4LTMSOBufSize = ltmso_buf.size;
  stt_stat.u4HLSBufSize = stt_v2_out.size;
  {
    stt_Unit units[] = {
      {0, &idx, sizeof(idx)},
      {1, reinterpret_cast<void*>(&stt_stat), sizeof(stt_stat)},
    };
    stt_Group group = {sizeof(units) / sizeof(*units), &units[0]};
    ISttMgr::GetInstance().SendSttCtrl(
        SttCtrl_SetStatPtr, &group, sizeof(group), NULL, 0);
  }

  // calc info for custom flow
  Cust_STT_Flow_Input_Calc_Param_T calcInfoForCustSTT;
  stt_Unit cust_units[] = {
    {0, &idx, sizeof(idx)},
    {1, &calcInfoForCustSTT, sizeof(calcInfoForCustSTT)},
  };
  stt_Group cust_group = {sizeof(cust_units) / sizeof(*cust_units),
                          &cust_units[0]};
  ISttMgr::GetInstance().SendSttCtrl(
      SttCtrl_SetCustomCalcInfo, &cust_group, sizeof(cust_group), NULL, 0);

  MY_LOGD("scenario=%d, multi_aao_en(%d) hdr_ratio(%d) awb_stat(%d) "
    "ae_stat(%d) ltm_en(%d) tsf_en(%d) width(%d -> %d) height(%d) "
    "awb_qbn(%d) is_reliable(%d) flash_stat(%d) stt_cnt(%d) "
    "sof_ts(%" PRIu64 ") driver_fid(%" PRIu64 ") aao_w_en(%d) aaho_w_en(%d) "
    "rgbw_mode(%d) hist_config(%d)\n",
    request.scenario, calc_out.hdr_mode, calc_out.hdr_ratio,
    awb_stat_en_status, calc_out.aaho_enable, calc_out.ltm_enable,
    calc_out.tsf_enable, pipe_width, calc_out.aao_width,
    calc_out.aao_height, awb_qbn, stt_stat.bIsReliable, stt_stat.u4FlashState,
    stt_stat.u4SttCount, stt_stat.u8HwTimeStamp, stt_stat.u8DriverFrameId,
    calc_out.aao_enable_w, calc_out.aaho_enable_w, mgr_param.sensor_rgbw_mode,
    stt_id);

  {
    stt_Unit units[] = {
      {0, &idx, sizeof(idx)},
      {1, &calc_out, sizeof(calc_out)},
    };
    stt_Group group = {sizeof(units) / sizeof(*units), &units[0]};
    ISttMgr::GetInstance().SendSttCtrl(
        SttCtrl_DoCalculation, &group, sizeof(group), NULL, 0);
  }
  return 0;
}

int32_t SttMgrAdapt::GetInfo(const Mgr3AParam& mgr_param,
                             stt_output_ctrl* const out,
                             stt_output_ctrl_v2* const out_v2) {
  auto& idx = mgr_param.comm->sensor_idx;
  // auto& req_id = mgr_param.request_id;
  auto uniq_ptr = std::make_unique<std::vector<uint8_t>>();
  int32_t ret = 0;
  stt_output_ctrl_v2::Value stt_v2_out = {};

  stt_Unit units[] = {
    {0, &idx, sizeof(idx)},
    {1, &uniq_ptr, sizeof(uniq_ptr)},
  };
  stt_Group group = {sizeof(units) / sizeof(*units), &units[0]};
  ret = ISttMgr::GetInstance().SendSttCtrl(
            SttCtrl_GetResult, &group, sizeof(group), NULL, 0);

  if (ret) {
    std::vector<uint8_t>* const output = uniq_ptr.get();
    auto p = reinterpret_cast<stt_output_info*>(output->data());
    auto& magic_num = p->magic_num;
    bool is_final = mgr_param.update_partial_result ? false : true;
    stt_output_ctrl::Key key = { .enq_id = p->driver_frame_id,
                                 .uniq_id = magic_num, .is_final = is_final };
    out->Write(key, std::move(uniq_ptr));

    uint64_t id = 0;
    stt_output_ctrl::Value lastout = {};
    if (out->ReadLast(id, lastout) != 0) {
      MY_LOGE("Fail to get STT last data to set weak pointer!\n");
      // stt_v2_out.wp.reset();
    } else {
      auto stt_info = reinterpret_cast<const stt_output_info*>
                      (lastout.sp_vec->data());
      stt_v2_out.wp = lastout.sp_vec;
      stt_v2_out.buf = reinterpret_cast<void*>(stt_info->raw_stat);
    }

    out_v2->Write(magic_num, &stt_v2_out);
  } else {
    // m_stt_out.wp.reset();;
    out_v2->Write(0, &stt_v2_out);
  }
  return 0;
}

int32_t SttMgrAdapt::Stop(const mtk_3a_stop& stop,
                          const Mgr3AParam& mgr_param,
                          SttInfo* const info_out) {
  auto& idx = mgr_param.comm->sensor_idx;
  auto& stop_out = info_out->stt_stop;
  stt_output_ctrl& output_ctrl = mgr_param._3a_output->stt;

  stt_Unit units[] = {
    {0, &idx, sizeof(idx)},
    {1, &stop_out, sizeof(stop_out)},
  };
  stt_Group group = {sizeof(units) / sizeof(*units), &units[0]};
  ISttMgr::GetInstance().SendSttCtrl(
            SttCtrl_Stop, &group, sizeof(group), NULL, 0);
  output_ctrl.clearQueue();

  return 0;
}

int32_t SttMgrAdapt::Uninit(const mtk_3a_uninit& uninit,
                            const Mgr3AParam& mgr_param,
                            SttInfo* const info_out) {
  auto& idx = mgr_param.comm->sensor_idx;
  auto& uninit_out = info_out->stt_uninit;
  stt_output_ctrl_v2* output_ctrl_v2 = &mgr_param._3a_output->stt_v2;

  stt_Unit units[] = {
    {0, &idx, sizeof(idx)},
    {1, &uninit_out, sizeof(uninit_out)},
  };
  stt_Group group = {sizeof(units) / sizeof(*units), &units[0]};
  ISttMgr::GetInstance().SendSttCtrl(
            SttCtrl_Uninit, &group, sizeof(group), NULL, 0);

  output_ctrl_v2->ReleaseWorkingBuf();
  MY_LOGD("Release Ring Buffer cnt: %zu, empty: %d\n",
      output_ctrl_v2->d_.size(), output_ctrl_v2->d_.empty());
  output_ctrl_v2->BufInfo();
  return 0;
}

int32_t SttMgrAdapt::GetStatSize() {
  return sizeof(aaa_stat_raw_data);
}

int32_t SttMgrAdapt::OfflineStat(offline_stat_info* stat_info) {
  auto& idx = stat_info->sensor_idx;
  MY_LOGD("SensorIdx(%d), Offline Stat\n", idx);
  {
    stat_info->ndd_data.stage = NSIspTuning::EStage_T::EStage_SWAA;
    stat_info->ndd_data.sensorId =
      static_cast<NSCam::TuningUtils::eSensorId>(idx);

    stt_Unit units[] = {
      {0, &idx, sizeof(idx)},
      {1, stat_info, sizeof(offline_stat_info)},
    };
    stt_Group group = {sizeof(units) / sizeof(*units), &units[0]};
    ISttMgr::GetInstance().SendSttCtrl(
        SttCtrl_OfflineCalculate, &group, sizeof(group), NULL, 0);
  }

  return 0;
}

int32_t SttMgrAdapt::CustExtendCalculate(const mtk_af_request& request,
                                         const MgrAFParam& mgr_param) {
  auto& idx = mgr_param.comm->sensor_idx;
  MY_LOGD("SensorIdx(%d)\n", idx);

  Cust_STT_Flow_Input_Calc_Stats_T statsInfoForCustSTT;
  stt_Unit cust_units[] = {
    {0, &idx, sizeof(idx)},
    {1, &statsInfoForCustSTT, sizeof(statsInfoForCustSTT)},
  };
  stt_Group cust_group = {sizeof(cust_units) / sizeof(*cust_units),
                          &cust_units[0]};
  ISttMgr::GetInstance().SendSttCtrl(
      SttCtrl_SetCustomExtendStats, &cust_group, sizeof(cust_group), NULL, 0);

  return 0;
}
