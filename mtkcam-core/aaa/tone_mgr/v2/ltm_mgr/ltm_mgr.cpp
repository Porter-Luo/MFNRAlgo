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
#define LOG_TAG "ltm_mgr"
#include <ltm_mgr.h>

// utils
#include <toneutil.h>
#include <tone_log_util.h>
#include <ltm_interpreter.h>
#include <algo_aosp_util.h>  // algo aosp utils
#include <mtkcam-interfaces/utils/debug/Properties.h>
#include <unordered_map>
#include "mtkcam-impl/utils/std/TracePlatform.h"  // CAM_TRACE_NAME

template <typename T>
struct INST_T{
    std::once_flag onceFlag;
    std::unique_ptr<T> instance;
};

#define MY_INST INST_T<LtmMgr>
static std::unordered_map<uint32_t, MY_INST> gMultiton;
static std::mutex g_multiton_lock;

namespace NSIspTuning {
LtmMgr* LtmMgr::getInstance(const uint32_t sensor_idx) {
  std::lock_guard<std::mutex> lock(g_multiton_lock);

  MY_INST& rSingleton = gMultiton[sensor_idx];
  std::call_once(rSingleton.onceFlag, [&] {
    rSingleton.instance = std::make_unique<LtmMgr>(sensor_idx);
  });

  return rSingleton.instance.get();
}

LtmMgr::LtmMgr(const uint32_t sensor_idx)
    : m_eSensorIdx(sensor_idx)
    , m_b_hdr_en(false)
    , m_bDisableForSmallSize(0)
    , m_LogEn(0)
    , m_algo_blk_num_x(0)
    , m_algo_blk_num_y(0)
    , m_mock_mode(0)
    , m_Env{}
    , m_algo_in{}
    , m_algo_out{}
    , m_algo_exif{}
    , m_algo_data{}
    , m_pipe_info{}
    , m_algo_sync_info{}
    , m_ext_func{}
    , m_ext_func_logi{}
    , m_act_win_x_start(0)
    , m_act_win_x_end(8191)
    , m_act_win_y_start(0)
    , m_act_win_y_end(8191)
    , m_algo_seamless_crop{0}
    , m_algo_cap_info{0}
    , m_algo_gyro_info{0}
    , m_b_subsample_mode(false) {
  m_LogEn = NSCam::Utils::Properties::property_get_int32(
                            "vendor.debug.ltm.log_en", 0);

  static_assert(sizeof(mtk_cam_uapi_regmap_raw_ltm) ==
                (sizeof(ltm_isp_info_t::p1_ltm_data)
                + sizeof(ltm_isp_info_t::p1_ltm_curve)
                + sizeof(ltm_isp_info_t::p1_ltm_clp)),
    "mgr struct not sync: mtk_cam_uapi_regmap_raw_ltm v.s. ltm_isp_info_t");

  static_assert(sizeof(exif_info) <= sizeof(ltm_isp_info_t::ltm_exif),
    "size of ltm_exif_info should less than ltm_exif pool size");

  ltm_init_v2(m_eSensorIdx, (struct ltm_env_info*)&m_Env, sizeof(m_Env));

  m_ext_func.print = &ltm_log_print;
  m_ext_func.get_prop = &GET_PROP_AOSP;
  m_ext_func.set_prop = &SET_PROP_AOSP;
  m_ext_func_logi.print = &ltm_logi_print;

  m_before_crop_size.w = 0;
  m_before_crop_size.h = 0;
  m_after_crop_size.w = 0;
  m_after_crop_size.h = 0;
}

LtmMgr::~LtmMgr() {
  toneutil_db_mapping_key tone_db_map_key = {0};
  toneutil_db_delete(m_eSensorIdx, &tone_db_map_key, sizeof(tone_db_map_key));
  TONE_LOG("toneutil_db_delete for idx %u", m_eSensorIdx);

  ltm_delete_v2(m_eSensorIdx);
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
void LtmMgr::calculatePostProcess() {
  std::lock_guard<std::mutex> lock(m_algo_out_lock);
  /* LTM P2 CT */
  uint32_t p2_ct = 0;
  {
    CAM_TRACE_NAME("LTM_ALG_SET_TARGET_CT");
    ltm_ctrl_v2(m_eSensorIdx, LTM_SET_TARGET_CT,
                nullptr, 0, &p2_ct, sizeof(uint32_t));
  }
  TONE_LOG_IF(m_LogEn, "[LTM_V2_Algo_OUT] "
              "ltm_curve_mode(%d) ltm_blk_y_num(%d) ltm_blk_x_num(%d) "
              "ltm_clipping_thd_sw(%d) ltm_clipping_thd_hw(%d) p2_ct(%d) "
              "ltm_map_log_en(%d) ltm_wgt_log_en(%d) ltm_montran_map_type(%d) "
              "ltm_tran_map_type(%d) ltm_tran_wgt_type(%d) "
              "ltm_tran_wgt(%d) ltm_range_scl(%d) ltm_gain_th(%d) "
              "ltm_gamma_en(%d) ltm_global_clipping_thd(%d) "
              "shift_bit(%d) ltms_glbhist_int(%d) ltms_blkhist_lb(%d) "
              "ltms_blkhist_mb(%d) ltms_blkhist_ub(%d) "
              "ltms_blkhist_int1(%d) ltms_blkhist_int2(%d) ltms_clp_hlthd(%d) "
              "ltms_clp_startbin(%d) ltms_clp_lb(%d) "
              "ltms_clp_hb(%d)\n",
              m_algo_out.ltm_out.ltm_result.ltm_curve_mode,
              m_algo_out.ltm_out.ltm_result.ltm_blk_y_num,
              m_algo_out.ltm_out.ltm_result.ltm_blk_x_num,
              m_algo_out.ltm_out.ltm_result.ltm_clipping_thd_sw,
              m_algo_out.ltm_out.ltm_result.ltm_clipping_thd_hw,
              p2_ct,
              m_algo_out.ltm_out.ltm_result.ltm_map_log_en,
              m_algo_out.ltm_out.ltm_result.ltm_wgt_log_en,
              m_algo_out.ltm_out.ltm_result.ltm_montran_map_type,
              m_algo_out.ltm_out.ltm_result.ltm_tran_map_type,
              m_algo_out.ltm_out.ltm_result.ltm_tran_wgt_type,
              m_algo_out.ltm_out.ltm_result.ltm_tran_wgt,
              m_algo_out.ltm_out.ltm_result.ltm_range_scl,
              m_algo_out.ltm_out.ltm_result.ltm_gain_th,
              m_algo_out.ltm_out.ltm_result.ltm_gamma_en,
              m_algo_out.ltms_out.ltm_global_clipping_thd,
              m_algo_out.ltms_out.shift_bit,
              m_algo_out.ltms_out.ltms_glbhist_int,
              m_algo_out.ltms_out.ltms_blkhist_lb,
              m_algo_out.ltms_out.ltms_blkhist_mb,
              m_algo_out.ltms_out.ltms_blkhist_ub,
              m_algo_out.ltms_out.ltms_blkhist_int1,
              m_algo_out.ltms_out.ltms_blkhist_int2,
              m_algo_out.ltms_out.ltms_clp_hlthd,
              m_algo_out.ltms_out.ltms_clp_startbin,
              m_algo_out.ltms_out.ltms_clp_lb,
              m_algo_out.ltms_out.ltms_clp_hb);
  if ((m_algo_out.ltm_out.ltm_result.ltm_blk_x_num == 0) ||
      (m_algo_out.ltm_out.ltm_result.ltm_blk_y_num == 0)) {
    TONE_ERR("[ALG_OUT] BLK_NUM is zero. (X:%d / Y:%d)",
            m_algo_out.ltm_out.ltm_result.ltm_blk_x_num,
            m_algo_out.ltm_out.ltm_result.ltm_blk_y_num);
  }
  m_algo_blk_num_x = m_algo_out.ltm_out.ltm_result.ltm_blk_x_num;
  m_algo_blk_num_y = m_algo_out.ltm_out.ltm_result.ltm_blk_y_num;
  {
    CAM_TRACE_NAME("LTM_ALG_SW_TO_HW");
    // LTMS
    mtk::isphal::v1_0::pack_ltms2reg(&m_algo_out, &m_LTMSReg_P1);
    // LTM
    mtk::isphal::v1_0::pack_ltm2reg(m_b_hdr_en, p2_ct,
                                    m_act_win_x_start, m_act_win_x_end,
                                    m_act_win_y_start, m_act_win_y_end,
                                    &m_algo_out, &m_LTMReg_P1, &m_LTMReg_P2);
  }
  {
    CAM_TRACE_NAME("LTM_ALG_GET_EXIF");
    ltm_ctrl_v2(m_eSensorIdx, LTM_GET_EXIF_INFO,
                nullptr, 0, &m_algo_exif, sizeof(m_algo_exif));
  }
  // // Multi-cam sync
  // if (!m_algo_in.is_slave) {
  //   CAM_TRACE_NAME("LTM_ALG_GET_SYNC");
  //   std::lock_guard<std::mutex> lock(m_algo_sync_info_lock);
  //   ltm_ctrl_v2(m_eSensorIdx, LTM_GET_MULTICAM_SYNC_INFO,
  //               nullptr, 0, &m_algo_sync_info, sizeof(m_algo_sync_info));
  // }
  return;
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
void LtmMgr::fwAlgoCalculateLtmMain() {
  std::lock_guard<std::mutex> lock(m_algo_out_lock);
  CAM_TRACE_NAME("LTM_ALG_MAIN");
  ltm_ltms_main_v2(m_eSensorIdx,
                   &m_algo_in, sizeof(m_algo_in),
                   &m_algo_out, sizeof(m_algo_out));
  return;
}

void LtmMgr::setAEInfo(const ae_isp_info_t& rAE_Info,
                       struct ltm_ae_info& ae_info) {
  CAM_TRACE_NAME("LTM_MGR_setAEInfo");
  /* temporal smooth */
  ae_info.ae_cwv = rAE_Info.isp_data.u4CWValue;
  ae_info.ae_cwr = rAE_Info.isp_data.i4AEPureCwr;
  ae_info.ae_stable = rAE_Info.isp_data.bAEStable;
  ae_info.ae_finer_ev_idx_base = 10;
  ae_info.ae_touch_flag = rAE_Info.isp_data.bAETouchEnable;
  /* face state (HT) */
  ae_info.face_ae_stable = rAE_Info.isp_data.u4FaceAEStable;
  ae_info.enable_face_ae = rAE_Info.isp_data.bEnableFaceAE;
  ae_info.face_state = rAE_Info.isp_data.uFaceState;
  ae_info.face_robust_cnt = rAE_Info.isp_data.u4FaceRobustCnt;
  ae_info.face_robust_trust_cnt = rAE_Info.isp_data.u4FaceRobustTrustCnt;
  ae_info.fd_lock_maxcnt = rAE_Info.isp_data.u4FD_Lock_MaxCnt;
  ae_info.fd_drop_temp_smooth = rAE_Info.isp_data.u4FDDropTempSmoothCnt;
  ae_info.ot_face_cnt = rAE_Info.isp_data.u4OTFaceTrustCnt;
  ae_info.ot_face_time_out_lock_ae = rAE_Info.isp_data.bOTFaceTimeOutLockAE;
  /* ltmso configure */
  ae_info.cur_hdr_ratio = rAE_Info.calc_table.full_ratio;
  ae_info.isp_gain = rAE_Info.exp_table.table[AE_EXP_MODE_NE_T].isp_gain;  //?

  ae_info.isp_request_num = rAE_Info.isp_data.u4RequestNum;
  ae_info.face_area.count = rAE_Info.isp_data.u4FaceNum;
  ae_info.face_area.p_area =
    reinterpret_cast<struct ltm_ae_meter_area*>(
      const_cast<AEMeterAreaInfo*>(rAE_Info.isp_data.FDArea));
  ae_info.aao_hdr_ratio = rAE_Info.calc_table.full_ratio;  //?
  /* Centralized tone */
  ae_info.centralized_tone_info.tmp = 0;

  ae_info.bv = rAE_Info.isp_data.i4BVvalue_x10;
  ae_info.delta_ev = -1 * rAE_Info.isp_data.i4AEEV_Diff_x1000;
  ae_info.subsample_en = rAE_Info.isp_data.bAESubsample_en;
  ae_info.fd_y = rAE_Info.isp_data.i4Crnt_FDY;
  ae_info.ae_cache_hit_en = rAE_Info.isp_data.i4AECacheHit_en;
}

void LtmMgr::DoHeavyLoadStuffs() {
  toneutil_init_info toneDB_init;
  toneDB_init.func_set.print = &algo_log_print;
  toneDB_init.func_set.get_prop = &GET_PROP_AOSP;
  toneDB_init.func_set.set_prop = &SET_PROP_AOSP;

  toneutil_init(m_eSensorIdx, &toneDB_init, sizeof(toneDB_init));

  TONE_LOG("toneutil_init for idx %u", m_eSensorIdx);
}

void LtmMgr::Init(const tone_init_info& init_info) {
  m_mock_mode = init_info.mock_mode;
}

void LtmMgr::Config(const tone_config_info& config_info) {
  m_b_hdr_en = config_info.isp_hdr_en;
  m_act_win_x_start = config_info.ActWinXStart;
  m_act_win_x_end = config_info.ActWinXEnd;
  m_act_win_y_start = config_info.ActWinYStart;
  m_act_win_y_end = config_info.ActWinYEnd;
  m_b_subsample_mode = config_info.is_subsample_mode;
}

void LtmMgr::Start(const tone_start_info& start_info) {
  {
    CAM_TRACE_NAME("LTM_ALG_START");
    ltm_start_v2(m_eSensorIdx);
  }
  {
    CAM_TRACE_NAME("LTM_ALG_GET_EXT_FUNC");
    ltm_ctrl_v2(m_eSensorIdx, LTM_GET_EXT_FUNC,
                &m_ext_func, sizeof(m_ext_func), nullptr, 0);
    ltm_ctrl_v2(m_eSensorIdx, LTM_SET_LOG_I,
                &m_ext_func_logi, sizeof(m_ext_func_logi), nullptr, 0);
  }

  // seamless
  m_algo_seamless_crop = {0};
  m_before_crop_size.w = 0;
  m_before_crop_size.h = 0;
  m_after_crop_size.w = 0;
  m_after_crop_size.h = 0;
}

void LtmMgr::SetParams(const tone_input_info& input_info) {
  CAM_TRACE_NAME("LTM_MGR_SetParams");

  // Update Mapping Key
  struct ltm_mapping_key& mapping_key = m_Env.mapping_key;
  mapping_key.action        = input_info.mapping_info.eAction;
  mapping_key.app           = input_info.mapping_info.eApp;
  mapping_key.cameraModule  = input_info.mapping_info.eCameraModule;
  mapping_key.custom        = input_info.mapping_info.eCustom;
  mapping_key.customFeature = input_info.mapping_info.eCustomFeature;
  mapping_key.feature       = input_info.mapping_info.eFeature;
  mapping_key.flash         = input_info.mapping_info.eFlash;
  mapping_key.project       = input_info.mapping_info.eProject;
  mapping_key.sensorFeature = input_info.mapping_info.eSensorFeature;
  mapping_key.sensorMode    = input_info.mapping_info.eSensorMode;
  mapping_key.YUVSize       = input_info.mapping_info.eYUVSize;
  mapping_key.zoom          = input_info.mapping_info.eZoom;
  mapping_key.stage         = input_info.mapping_info.eStage;
  mapping_key.flashDevice   = 0;
  mapping_key.sensor        = input_info.sen_dev_id;

  {
    CAM_TRACE_NAME("LTM_ALG_SET_ENV");
    ltm_ctrl_v2(m_eSensorIdx, LTM_SET_ENV_INFO,
                &m_Env, sizeof(m_Env), nullptr, 0);
  }
  {
    CAM_TRACE_NAME("LTM_ALG_GET_EXT_FUNC");
    ltm_ctrl_v2(m_eSensorIdx, LTM_GET_EXT_FUNC,
                &m_ext_func, sizeof(m_ext_func), nullptr, 0);
    ltm_ctrl_v2(m_eSensorIdx, LTM_SET_LOG_I,
                &m_ext_func_logi, sizeof(m_ext_func_logi), nullptr, 0);
  }
  {
    CAM_TRACE_NAME("LTM_ALG_GET_60_FPS");
    ltm_ctrl_v2(m_eSensorIdx, LTM_ALG_GET_60_FPS,
                &m_b_subsample_mode, sizeof(bool), nullptr, 0);
  }
  m_algo_gyro_info.gyro_acc[0] = input_info.acceValue[0] * 100;
  m_algo_gyro_info.gyro_acc[1] = input_info.acceValue[1] * 100;
  m_algo_gyro_info.gyro_acc[2] = input_info.acceValue[2] * 100;
  m_algo_gyro_info.gyro_rot[0] = input_info.gyroValue[0] * 100;
  m_algo_gyro_info.gyro_rot[1] = input_info.gyroValue[1] * 100;
  m_algo_gyro_info.gyro_rot[2] = input_info.gyroValue[2] * 100;
  TONE_LOG_IF(m_LogEn, "[GYRO] ACC:%f/%f/%f ROT:%f/%f/%f"
      " ==> ACC:%d/%d/%d ROT:%d/%d/%d",
      input_info.acceValue[0], input_info.acceValue[1],
      input_info.acceValue[2], input_info.gyroValue[0],
      input_info.gyroValue[1], input_info.gyroValue[2],
      m_algo_gyro_info.gyro_acc[0], m_algo_gyro_info.gyro_acc[1],
      m_algo_gyro_info.gyro_acc[2], m_algo_gyro_info.gyro_rot[0],
      m_algo_gyro_info.gyro_rot[1], m_algo_gyro_info.gyro_rot[2]);
  {
    CAM_TRACE_NAME("LTM_ALG_GET_GYRO_INFO");
    ltm_ctrl_v2(m_eSensorIdx, LTM_ALG_GET_GYRO_INFO,
                &m_algo_gyro_info, sizeof(m_algo_gyro_info), nullptr, 0);
  }
  m_b_hdr_en = input_info.isp_hdr_en;

  // seamless handling
  // algo need FOV change when switch
  if (input_info.is_seamless) {
    TONE_LOG_IF(m_LogEn, "[LTM_SEAMLESS] is_seamless(%d), "
                "before_crop(w:%d / h:%d), after_crop(w:%d / h:%d), "
                "prv_before_crop(w:%d / h:%d), prv_after_crop(w:%d / h:%d)",
                input_info.is_seamless,
                input_info.before_crop_size.w, input_info.before_crop_size.h,
                input_info.after_crop_size.w, input_info.after_crop_size.h,
                m_before_crop_size.w, m_before_crop_size.h,
                m_after_crop_size.w, m_after_crop_size.h);
    // sensor crop to others mode, need to revert
    if ((input_info.before_crop_size == input_info.after_crop_size) &&
        (m_before_crop_size != m_after_crop_size)) {
      m_algo_seamless_crop.before_crop_wd = m_after_crop_size.w;
      m_algo_seamless_crop.before_crop_ht = m_after_crop_size.h;
      m_algo_seamless_crop.after_crop_wd = m_before_crop_size.w;
      m_algo_seamless_crop.after_crop_ht = m_before_crop_size.h;
    } else {
      m_algo_seamless_crop.before_crop_wd = input_info.before_crop_size.w;
      m_algo_seamless_crop.before_crop_ht = input_info.before_crop_size.h;
      m_algo_seamless_crop.after_crop_wd = input_info.after_crop_size.w;
      m_algo_seamless_crop.after_crop_ht = input_info.after_crop_size.h;
    }
    TONE_LOG_IF(m_LogEn, "[LTM_SEAMLESS][LTM_SET_SEAMLESS_CROP_INFO] "
                "before_crop(w:%d / h:%d), after_crop(w:%d / h:%d)",
                m_algo_seamless_crop.before_crop_wd,
                m_algo_seamless_crop.before_crop_ht,
                m_algo_seamless_crop.after_crop_wd,
                m_algo_seamless_crop.after_crop_ht);
    {
      CAM_TRACE_NAME("LTM_ALG_SET_SEAMLESS_CROP_INFO");
      ltm_ctrl_v2(m_eSensorIdx, LTM_SET_SEAMLESS_CROP_INFO,
                  &m_algo_seamless_crop, sizeof(m_algo_seamless_crop),
                  nullptr, 0);
    }
    m_before_crop_size = input_info.before_crop_size;
    m_after_crop_size = input_info.after_crop_size;
  }
}

void LtmMgr::Calculate(const tone_calc_info& calc_info) {
  if (m_mock_mode)
    return;

  CAM_TRACE_NAME("LTM_MGR_Calculate");
  m_algo_in.vhdr_state = calc_info.vhdr_state;
  m_algo_in.isp_request_num = calc_info.isp_request_num;

  /* Statistics */
  m_algo_in.ltm_statistics = reinterpret_cast<struct ltm_stat_info*>(
                              const_cast<struct aaa_stat_raw_data*>(
                                            calc_info.stat_raw_data));

  /* ISP Info */
  m_algo_in.isp_info.tsf_info.isp_request_num_ra = calc_info.ra_req_num;
  m_algo_in.isp_info.tsf_info.isp_request_num_addr = calc_info.tsf_req_num;
  m_algo_in.isp_info.tsf_info.p_tsf_table_addr =
    const_cast<void*>(calc_info.p_tsf_table_addr);
  m_algo_in.isp_info.tsf_info.grid_y_num = calc_info.i4GridX;
  m_algo_in.isp_info.tsf_info.grid_x_num = calc_info.i4GridY;
  m_algo_in.isp_info.tsf_info.ra = calc_info.lsc_ra;

  // Capture info
  {
    CAM_TRACE_NAME("LTM_ALG_GET_CAP_INFO");
    m_algo_cap_info.is_non_zsd_cap = calc_info.is_Normal_Cap;
    m_algo_cap_info.is_high_quality_cap = calc_info.is_HQC_Cap;
    ltm_ctrl_v2(m_eSensorIdx, LTM_GET_CAP_INFO,
                &m_algo_cap_info, sizeof(m_algo_cap_info),
                nullptr, 0);
  }

  /* AE Info */
  setAEInfo(calc_info.ae_info, m_algo_in.ae_info);

  {
    CAM_TRACE_NAME("LTM_ALG_GET_PIPE_INFO");
    m_pipe_info.pipe_info = calc_info.p_ae_pipe_info_addr;
    m_pipe_info.pipe_info_size = calc_info.ae_pipe_info_size;
    ltm_ctrl_v2(m_eSensorIdx, LTM_GET_PIPE_INFO,
                &m_pipe_info, sizeof(m_pipe_info), nullptr, 0);
  }

  {
    CAM_TRACE_NAME("LTM_ALG_AE_EXP_SIZE");
    uint32_t size = sizeof(ae_exposure_setting);
    ltm_ctrl_v2(m_eSensorIdx, LTM_SET_EXP_SETTING_SIZE,
                &size, sizeof(uint32_t), nullptr, 0);
  }
  {
    CAM_TRACE_NAME("LTM_ALG_AE_CALC_SIZE");
    uint32_t size = sizeof(ae_calculation_setting);
    ltm_ctrl_v2(m_eSensorIdx, LTM_SET_CALC_SETTING_SIZE,
                &size, sizeof(uint32_t), nullptr, 0);
  }
  {
    CAM_TRACE_NAME("LTM_ALG_APPLY_EXP");
    ltm_ctrl_v2(m_eSensorIdx, LTM_SET_APPLY_EXP_SETTING,
                const_cast<ae_exposure_setting_table*>(
                  &(calc_info.ae_info.exp_table)),
                sizeof(ae_exposure_setting_table), nullptr, 0);
  }
  {
    CAM_TRACE_NAME("LTM_ALG_APPLY_CALC");
    ltm_ctrl_v2(m_eSensorIdx, LTM_SET_APPLY_CALC_SETTING,
                const_cast<ae_calculation_setting_table*>(
                  &(calc_info.ae_info.calc_table)),
                sizeof(ae_calculation_setting_table), nullptr, 0);
  }
  {
    CAM_TRACE_NAME("LTM_ALG_STT_EXP");
    ltm_ctrl_v2(m_eSensorIdx, LTM_SET_STT_EXP_SETTING,
                const_cast<ae_exposure_setting_table*>(
                  &(calc_info.ae_stat_info->ae_exp_table)),
                sizeof(ae_exposure_setting_table), nullptr, 0);
  }
  {
    CAM_TRACE_NAME("LTM_ALG_STT_CALC");
    ltm_ctrl_v2(m_eSensorIdx, LTM_SET_STT_CALC_SETTING,
                const_cast<ae_calculation_setting_table*>(
                  &(calc_info.ae_stat_info->ae_calc_table)),
                sizeof(ae_calculation_setting_table), nullptr, 0);
  }

  /* AE Lock info */
  {
    CAM_TRACE_NAME("LTM_ALG_GET_AE_LOCK_INFO");
    bool bAELock = calc_info.ae_info.isp_data.bAELock;
    ltm_ctrl_v2(m_eSensorIdx, LTM_GET_AE_LOCK_INFO,
                &bAELock, sizeof(bool), nullptr, 0);
  }

  /* AE Manual EXP info */
  {
    CAM_TRACE_NAME("LTM_ALG_GET_AE_MANUAL_INFO");
    bool bManualAE = calc_info.ae_info.isp_data.bManualAE;
    ltm_ctrl_v2(m_eSensorIdx, LTM_GET_AE_MANUAL_INFO,
                &bManualAE, sizeof(bool), nullptr, 0);
  }

  /* AE EV Comp */
  {
    CAM_TRACE_NAME("LTM_ALG_LTM_SET_APP_EV");
    int32_t AEComp = calc_info.ae_info.isp_data.i4AEComp;
    ltm_ctrl_v2(m_eSensorIdx, LTM_SET_APP_EV,
                &AEComp, sizeof(int32_t), nullptr, 0);
  }

  /* LTM Multicam Sync Info */
  m_algo_in.is_slave = calc_info.is_slave;
  m_algo_in.multicam_sync_info = m_algo_sync_info;
  m_algo_in.ltm_hw_enable = 1;
  m_algo_in.flash_status = calc_info.is_flashed_Stt;

  /* Run Main Function */
  if (m_algo_in.is_slave) {
    std::lock_guard<std::mutex> lock(m_algo_out_lock);
    m_algo_out.isp_request_num = calc_info.isp_request_num;
    TONE_LOG_IF(m_LogEn, "[REQ:%d] Move LTM calculate of slave-cam(%u) "
                "from 2A stage to sycn stage.",
                m_algo_out.isp_request_num , m_eSensorIdx);
  } else {
    fwAlgoCalculateLtmMain();
    calculatePostProcess();
    // Algo Data Dump
    {
      CAM_TRACE_NAME("LTM_ALG_DATA_DUMP");
      ltm_ctrl_v2(m_eSensorIdx, LTM_SET_ALGO_DATA_BUF_AND_SIZE,
                  nullptr, 0, &m_algo_data, sizeof(m_algo_data));
    }
    TONE_LOG_IF(m_LogEn, "[LTM_ALG_DATA] addr:%p, size:%d",
                m_algo_data.buf, m_algo_data.size);
  }
}

void LtmMgr::GetInfo(std::vector<uint8_t>* const output_info,
                     const tone_camsys_info& camsys_info) {
  CAM_TRACE_NAME("LTM_MGR_GetInfo");
  auto p = reinterpret_cast<tone_output_info*>(output_info->data());
  // Camsys driver re-config
  if (camsys_info.is_change || (m_mock_mode != 0)) {
    int32_t ret = 0;
    uint32_t blk_num_x = 0, blk_num_y = 0;
    if (m_mock_mode == 0) {
      ret = mtk::isphal::v1_0::getBLK_NUM(camsys_info.frz_width,
                                          camsys_info.frz_height,
                                          &blk_num_x,
                                          &blk_num_y);
    } else {
      blk_num_x = 2;
      blk_num_y = 2;
    }
    if (ret < 0) {
      TONE_ERR("get blk_num fail.");
    }
    if ((blk_num_x == 0) || (blk_num_y == 0)) {
      m_bDisableForSmallSize = true;
    }
    TONE_LOG("[CONFIG_SIZE][SenId:%u] size(w:%d/h:%d), "
             "blx_num(x:%d/y:%d) ==> blk_num(x:%d/y:%d)",
             m_eSensorIdx, camsys_info.frz_width, camsys_info.frz_height,
             m_algo_blk_num_x, m_algo_blk_num_y,
             blk_num_x, blk_num_y);
    m_Env.blk_x_num = blk_num_x;
    m_Env.blk_y_num = blk_num_y;
    if ((m_algo_blk_num_x != blk_num_x) || (m_algo_blk_num_y != blk_num_y)) {
      /*
       * ltm_init_v2 will not use blk_num in m_Env,
       * need to call LTM_SET_ENV_INFO to update blk_num to ltm algo.
       */
      {
        CAM_TRACE_NAME("LTM_ALG_INIT");
        ltm_init_v2(m_eSensorIdx, &m_Env, sizeof(m_Env));
      }
    }
    {
      CAM_TRACE_NAME("LTM_ALG_SET_ENV");
      ltm_ctrl_v2(m_eSensorIdx, LTM_SET_ENV_INFO,
                  &m_Env, sizeof(m_Env), nullptr, 0);
    }
    {
      std::lock_guard<std::mutex> lock(m_algo_out_lock);
      CAM_TRACE_NAME("LTM_ALG_GET_LAST");
      get_last_result(m_eSensorIdx, &m_algo_out, sizeof(m_algo_out));
    }
    calculatePostProcess();
  }
  // for 3a metabuf
  // LTMS
  p->ltms_r1 = m_LTMSReg_P1;
  {
    std::lock_guard<std::mutex> lock(m_algo_out_lock);
    p->ltms_param.ratio_x_start =
      m_algo_out.ltms_out.ltms_glbhist_window_rat.ratio_x_start;
    p->ltms_param.ratio_y_start =
      m_algo_out.ltms_out.ltms_glbhist_window_rat.ratio_y_start;
    p->ltms_param.ratio_x_end =
      m_algo_out.ltms_out.ltms_glbhist_window_rat.ratio_x_end;
    p->ltms_param.ratio_y_end =
      m_algo_out.ltms_out.ltms_glbhist_window_rat.ratio_y_end;
    p->ltms_param.ltms_gamma_en = m_algo_out.ltms_out.ltms_gamma_en;
    p->ltm_awb_info = m_algo_out.ltm_out.ltm_awb_info;
  }

  // LTM
  p->ltm_r1 = m_LTMReg_P1;

  // Pass LTM setting to ISP
  memcpy(&(p->ltm_isp_info.p1_ltm_data[0]), &m_LTMReg_P1,
         sizeof(p->ltm_isp_info.p1_ltm_data));
  memcpy(&(p->ltm_isp_info.p1_ltm_curve[0]), &(m_LTMReg_P1.LTMTC_CURVE[0]),
         sizeof(p->ltm_isp_info.p1_ltm_curve));
  memcpy(&(p->ltm_isp_info.p1_ltm_clp[0]), &(m_LTMReg_P1.LTMTC_CLP[0]),
         sizeof(p->ltm_isp_info.p1_ltm_clp));
  memcpy(&(p->ltm_isp_info.p2_ltm_data[0]), &m_LTMReg_P2,
         sizeof(p->ltm_isp_info.p2_ltm_data));
  memcpy(&(p->ltm_isp_info.p2_ltm_curve[0]), &(m_LTMReg_P2.LTMTC_CURVE[0]),
         sizeof(p->ltm_isp_info.p2_ltm_curve));
  memcpy(&(p->ltm_isp_info.p2_ltm_clp[0]), &(m_LTMReg_P2.LTMTC_CLP[0]),
         sizeof(p->ltm_isp_info.p2_ltm_clp));

  // EXIF
  p->ltm_isp_info.ltm_exif_size = sizeof(struct exif_info);
  memcpy(&(p->ltm_isp_info.ltm_exif[0]), &m_algo_exif,
         sizeof(struct exif_info));

  p->ltm_isp_info.ltm_valid = m_bDisableForSmallSize ? false : true;
  p->p_ltm_alg_data = m_algo_data.buf;
  p->ltm_alg_data_size = m_algo_data.size;
}

void LtmMgr::Stop(const tone_stop_info& stop_info) {}

void LtmMgr::Uninit(const tone_uninit_info& uninit_info) {}

void LtmMgr::NotifyEventDue(const uint64_t& request_id) {
  CAM_TRACE_NAME("LTM_ALG_GET_DUE");
  uint64_t req_id = request_id;
  ltm_ctrl_v2(m_eSensorIdx, LTM_GET_RPE_FRAME_DUE_INFO,
              &req_id, sizeof(req_id), nullptr, 0);
}

}  // namespace NSIspTuning
