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
#ifndef AAA_TONE_MGR_V4_LTM_MGR_LTM_MGR_H_
#define AAA_TONE_MGR_V4_LTM_MGR_LTM_MGR_H_

// tone util
#include <tone_mgr_struct.h>
// dynamic algo
#include <cpu_ltm_algo_ctrl.h>

// c system
#include <array>
#include <memory>
#include <vector>
#include <mutex>

// CAM_TRACE_NAME
#include "mtkcam-impl/utils/std/TracePlatform.h"

namespace NSIspTuning {
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
// LTM Manager
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
class LtmMgr {
 public:
    static LtmMgr* getInstance(const uint32_t sensor_idx);

 private:
    uint32_t m_eSensorIdx;
    uint64_t m_userId;
    bool m_b_rgbwm;
    bool m_b_hdr_en;
    bool m_bDisableForSmallSize;  // for size too small
    int32_t m_LogEn;
    uint32_t m_algo_blk_num_x;
    uint32_t m_algo_blk_num_y;
    uint32_t m_mock_mode;
    uint32_t m_sttFalshStatus = 0;
    uint32_t m_flashStatus = 0;
    uint32_t m_flash3aAction = 0;
    // dynamic algo
    struct ltm_env_info m_Env;
    struct ltm_ltms_main_in m_algo_in;
    struct ltm_ltms_main_out m_algo_out;
    mutable std::mutex m_algo_out_lock;
    struct exif_info m_algo_exif;
    struct ltm_algo_data_dump_info m_algo_data;
    struct ltm_pipe_info m_pipe_info;
    struct ltm_start_setting m_start_setting;
    struct ltm_multicam_sync_info_v2 m_algo_sync_info;
    mutable std::mutex m_algo_sync_info_lock;
    struct ltm_ext_func_set m_ext_func;
    struct ltm_log_i m_ext_func_logi;
    struct ltm_seamless_crop_info m_algo_seamless_crop;
    struct cap_info m_algo_cap_info;
    struct ltm_gyro_info m_algo_gyro_info;
    struct ltm_isz_info m_algo_isz_info;
    // final settings
    mtk_cam_uapi_regmap_raw_ltms m_LTMSReg_P1;
    mtk_cam_uapi_regmap_raw_ltm m_LTMReg_P1;
    mtk_cam_uapi_regmap_raw_ltm m_LTMReg_P2;
    mtk_cam_uapi_regmap_raw_ltms m_LTMSReg_P1_W;
    mtk_cam_uapi_regmap_raw_ltm m_LTMReg_P1_W;
    mtk_cam_uapi_regmap_raw_ltm m_LTMReg_P2_W;
    // AE LTM ACT WIN Info
    int32_t m_act_win_x_start;
    int32_t m_act_win_x_end;
    int32_t m_act_win_y_start;
    int32_t m_act_win_y_end;
    // TG Size
    NSCam::MSize m_tg_size;
    // seamless crop info
    NSCam::MSize m_before_crop_size;
    NSCam::MSize m_after_crop_size;
    bool m_b_subsample_mode;
    uint32_t m_bin_sum_ratio;
    int32_t m_sensor_sensitivity;
    int64_t m_sensor_exposure;
    bool m_is_APP_manual;
    bool m_algo_out_valid;
    uint32_t m_sync_mode;
    int32_t m_first_isz_req;
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:
    explicit LtmMgr(const uint32_t sensor_idx);
    virtual ~LtmMgr();
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//  Operations.
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:
    /**
     * @Do some heavy loading stuffs (eg: load DB) when boot up
     */
    void DoHeavyLoadStuffs();
    void Init(const tone_init_info& init_info);
    void Config(const tone_config_info& config_info);
    void Start(const tone_start_info& start_info);
    void SetParams(const tone_input_info& input_info);
    void Calculate(const tone_calc_info& calc_info);
    void GetInfo(std::vector<uint8_t>* const output_info,
                 const tone_camsys_info& camsys_info);
    void Stop(const tone_stop_info& stop_info);
    void Uninit(const tone_uninit_info& uninit_info);
    void NotifyEventDue(const uint64_t& request_id);

    void fwAlgoCalculateLtmMain();

    void calculatePostProcess();

    void getAlgoOut(struct ltm_ltms_main_out* pAlgoOut) {
        std::lock_guard<std::mutex> lock(m_algo_out_lock);
        if (!m_algo_out_valid) {
          CAM_TRACE_NAME("LTM_ALG_GET_LAST");
          get_last_result_v3(m_eSensorIdx, m_userId,
                             &m_algo_out, sizeof(m_algo_out));
        }
        ::memcpy(pAlgoOut,
                 &m_algo_out,
                 sizeof(ltm_ltms_main_out));
    }

    void setAlgoOut(struct ltm_ltms_main_out* pAlgoOut) {
        std::lock_guard<std::mutex> lock(m_algo_out_lock);
        ::memcpy(&m_algo_out,
                 pAlgoOut,
                 sizeof(ltm_ltms_main_out));
    }

    void getSyncInfo(struct ltm_multicam_sync_info_v2* pLast_LTMSyncInfo) {
        std::lock_guard<std::mutex> lock(m_algo_sync_info_lock);
        ::memcpy(pLast_LTMSyncInfo,
                 &m_algo_sync_info,
                 sizeof(ltm_multicam_sync_info_v2));
    }

    void setSyncInfo(struct ltm_multicam_sync_info_v2* pLast_LTMSyncInfo) {
        ::memcpy(&m_algo_in.multicam_sync_info,
                 pLast_LTMSyncInfo,
                 sizeof(ltm_multicam_sync_info_v2));
    }

 private:
    void setAEInfo(const ae_isp_info_t& rAEInfo,
                   struct ltm_ae_info& rLTM_AEInfo);
};
};  // namespace NSIspTuning
#endif  // AAA_TONE_MGR_V4_LTM_MGR_LTM_MGR_H_
