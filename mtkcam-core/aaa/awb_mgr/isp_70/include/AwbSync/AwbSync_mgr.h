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
/* MediaTek Inc. (C) 2020. All rights reserved.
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
#ifndef AAA_AWB_MGR_ISP_70_INCLUDE_AWBSYNC_AWBSYNC_MGR_H_
#define AAA_AWB_MGR_ISP_70_INCLUDE_AWBSYNC_AWBSYNC_MGR_H_

#include <mtkcam-interfaces/aaahal/aaa_hal_ctrl/ISync3AData.h>  // for Sync2AMode
#include <mtkcam-interfaces/utils/std/ULog.h>
#include <stat_common.h>
#include <awbsync_algo_if.h>
#include <awbsync_err_code.h>
#include <atomic>
#include <map>
#include <mutex>
#include <vector>
#include <memory>

typedef struct {
  // std::vector<void*> stt_buf;
  uint32_t stat_line_size;
  uint32_t ccm[9];
  std::vector<void*> aao_hls_data;
} cam_data;

typedef struct {
  uint32_t master_idx;
  int32_t awb_master_idx;
  std::vector<uint32_t> v_slave_idx;
  uint32_t feature_type;
  uint32_t sync_mode;
  uint32_t low_fps_hint;
  uint32_t off_sync_hint;
  cam_data camera_data[SYNC_AWB_CAM_NUM];
  std::vector<mtk::hal3a::fov_align_result> fov_align_result;
} syncawb_mgr_awb_data;

typedef struct {
  uint32_t cam_num;
  bool is_subsample;
  AWBSYNC_NVRAM_T awb_sync_param[SYNC_AWB_CAM_NUM];
} syncawb_mgr_init_data;

typedef struct {
    const char *db_path;
} syncawb_mgr_db_path;

typedef struct {
  std::shared_ptr<const std::vector<uint8_t>> sp;
} syncawb_mgr_hls_data;

typedef struct {
  // int32_t feature_mode;

  // DB key
  int32_t db_custom_00;
  int32_t db_project;
  int32_t db_sensor_id;
  int32_t db_action;
  int32_t db_sensor_mode;
  int32_t db_app;
  int32_t db_camera_module;

  // OTP data
  uint32_t gain_set_num;
  uint32_t gold_gain_high_i4R;
  uint32_t gold_gain_high_i4G;
  uint32_t gold_gain_high_i4B;
  uint32_t gold_gain_mid_i4R;
  uint32_t gold_gain_mid_i4G;
  uint32_t gold_gain_mid_i4B;
  uint32_t gold_gain_low_i4R;
  uint32_t gold_gain_low_i4G;
  uint32_t gold_gain_low_i4B;
  uint32_t unit_gain_high_i4R;
  uint32_t unit_gain_high_i4G;
  uint32_t unit_gain_high_i4B;
  uint32_t unit_gain_mid_i4R;
  uint32_t unit_gain_mid_i4G;
  uint32_t unit_gain_mid_i4B;
  uint32_t unit_gain_low_i4R;
  uint32_t unit_gain_low_i4G;
  uint32_t unit_gain_low_i4B;
} awbsync_config_info_t;

typedef enum {
    SYNC_AWB_STT_OK = 0,
    SYNC_AWB_STT_RESUME  = 1,
    SYNC_AWB_STT_NULL = 2
} AWB_SYNC_STT_STATE;


class AWBSyncMgr {
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  Ctor/Dtor.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 private:  ////    Disallowed.
  //  Copy constructor is disallowed.
  AWBSyncMgr(AWBSyncMgr const&);
  //  Copy-assignment operator is disallowed.
  AWBSyncMgr& operator=(AWBSyncMgr const&);

 public:  ////
  AWBSyncMgr();
  ~AWBSyncMgr();

  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  Operations.
  //++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 public:
  static AWBSyncMgr& getInstance();
  int create();
  int init(uint32_t sensor_idx, syncawb_mgr_init_data* init_in_data);
  int uninit();
  int main(const syncawb_mgr_awb_data* p_syncawb_data);
  MBOOL ctrl(uint32_t idx, uint32_t id, void* in, uint in_size,
             void* out, uint out_size);
  MBOOL config(uint32_t id, const awbsync_config_info_t& awbsync_config_info);
  void calc_otp_data(
                 const awbsync_config_info_t* awbsync_config_info,
                 sync_awb_otp_gain* otp_gain);

  //+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
  //  Data member
  //+++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
 private:
  std::mutex unit_flag_LOCK;
  int32_t unit_flag;
  MINT32 m_i4DgbLog;
  MINT32 m_i4DbgCatEnable;
  bool m_subsample_hint;
  // std::shared_ptr<const std::vector<uint8_t>> m_stt_sp;
  std::map<uint32_t, std::shared_ptr<const std::vector<uint8_t>>> m_stt_sp;
  std::map<uint32_t, uint32_t> m_stt_state;
  std::vector<uint32_t> m_sensor_idx;
  const char *m_db_path;
  /**
   * @brief collect sync awb algo input data
   * @param [in] sensor_idx: sensor idx
   * @param [in] r_sync3a_awb_data: sync awb algo data
   * @param [in] pAwbSyncInput: sync awb algo input struct
   * @return
   */
  int CollectSyncAwbData(const uint32_t& sensor_idx,
                          const syncawb_mgr_awb_data* syncawb_data,
                          void* pAwbSyncInput,
                          int32_t syncmethod, void* stt_data);
  bool update(const syncawb_mgr_awb_data* r_sync3a_awb_data,
              void* pAwbSyncInput,
              void* pAwbSyncOutput);
};
#endif  // AAA_AWB_MGR_ISP_70_INCLUDE_AWBSYNC_AWBSYNC_MGR_H_
