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
#define LOG_TAG "tone_sync_mgr"

#include <tone_sync_mgr.h>
#include <ltm_mgr.h>
#include <mtkcam-interfaces/aaahal/aaa_hal_ctrl/ISync3AData.h>
#include <mtkcam-interfaces/utils/debug/Properties.h>
#include <mtkcam-interfaces/utils/std/ULog.h>
#include <algo_aosp_util.h>  // algo aosp utils
// dynamic algo
#include <ltm_sync_if.h>

CAM_ULOG_DECLARE_MODULE_ID(MOD_HALISP_REQUEST);

#define MY_LOGD(fmt, arg...) CAM_ULOGMD("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGW(fmt, arg...) CAM_ULOGMW("[%s] " fmt, __FUNCTION__, ##arg)
#define MY_LOGE(fmt, arg...) CAM_ULOGME("[%s] " fmt, __FUNCTION__, ##arg)

#define MY_LOGD_IF(cond, ...) \
  do {                        \
    if ((cond)) {             \
      MY_LOGD(__VA_ARGS__);   \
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

#define MAX_CTRL_NUM 10
#define MAX_IDX 20

#define SET_UNIT_ITEM(dst, h, src) { \
    dst.header = h; \
    dst.size = sizeof(src); \
    dst.ptr = &src; \
}

#define SET_SYNC_UNIT_ITEM(dst, i, h, src) { \
    SET_UNIT_ITEM(dst, h, src); \
    dst.cam_id = i; \
}

#define SET_SYNC_UNIT_ITEM_CNT(dst, i, h, src, count) { \
    SET_SYNC_UNIT_ITEM(dst, i, h, src); \
    count = count+1; \
}

// ltm sync struct
uint32_t count = 0;
static ltm_sync_group group_in = { 0 };
static ltm_sync_group group_out = { 0 };
static ltm_sync_unit unit_in[MAX_CTRL_NUM] = { 0 };
static ltm_sync_unit unit_out[MAX_CTRL_NUM] = { 0 };

static ltm_algo_ext_func_set ltm_func = { 0 };
static ltm_sync_main_in_common main_common = { 0 };
struct ltm_ltms_main_out curve[MAX_IDX] = { 0 };

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
ToneSyncMgr& ToneSyncMgr::getInstance() {
  static ToneSyncMgr singleton;
  return singleton;
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
ToneSyncMgr::ToneSyncMgr()
    : m_LogEn(0)
    , m_Lock() {
  m_LogEn = NSCam::Utils::Properties::property_get_int32(
                            "vendor.debug.ltm.log_en", 0);
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
ToneSyncMgr::~ToneSyncMgr() {}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
void ToneSyncMgr::fwAlgoCalculateLtmSyncInit() {
  ltm_sync_init(&group_in, sizeof(group_in));
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
int ToneSyncMgr::init() {
  count = 0;
  ltm_func.print = &ltm_log_print;
  ltm_func.get_prop = &GET_PROP_AOSP;
  ltm_func.set_prop = &SET_PROP_AOSP;

  SET_SYNC_UNIT_ITEM_CNT(unit_in[count], -1,
                         LTM_SYNC_INIT_EXT_FUNC,
                         ltm_func, count);
  group_in.count = count;
  group_in.group = &unit_in[0];
  fwAlgoCalculateLtmSyncInit();
  return 0;
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
void ToneSyncMgr::fwAlgoCalculateLtmSyncMain() {
  ltm_sync_main(&group_in, sizeof(group_in), &group_out, sizeof(group_out));
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
int ToneSyncMgr::SyncLTM(const tone_sync_param& sync_param) {
  MY_LOGD_IF(m_LogEn, "[LTM_IN] master_idx(%u) ae_master_idx(%d)",
             sync_param.master_idx, sync_param.ae_master_idx);
  // setup common info
  uint32_t master_idx = (sync_param.ae_master_idx != -1) ?
                        sync_param.ae_master_idx : sync_param.master_idx;
  uint32_t sync2a_mode = sync_param.sync2a_mode;
  if (sync2a_mode == mtk::hal3a::kSYNC2A_MODE_ALIGN &&
      master_idx == sync_param.self_sensor_idx) {
    return 0;
  }
  main_common.master_id = master_idx;
  main_common.cam_num = sync_param.v_slave_idx.size() + 1;
  main_common.user_id = 0x123456789;
  MY_LOGD_IF(m_LogEn, "[LTM_COMMON] master_id(%u) cam_num(%u) user_id(%#lx)",
             main_common.master_id, main_common.cam_num, main_common.user_id);

  // sync mode info
  ltm_sync_ctrl(LTM_SYNC_CTRL_SET_SYNC_MODE,
      &sync2a_mode, sizeof(sync2a_mode), nullptr, 0);
  MY_LOGD_IF(m_LogEn, "[LTM_SYNC_MODE] sync2a_mode(%u)", sync2a_mode);

  // sync scenario
  int32_t offline_sync =
    (sync_param.sync_scenario & mtk::hal3a::kSYNC3A_SCENARIO_OFFLINE_SYNC);
  ltm_sync_ctrl(LTM_GET_OFFLINE_SYNC_FLAG,
      &offline_sync, sizeof(offline_sync), nullptr, 0);
  MY_LOGD_IF(m_LogEn, "[LTM_OFFLINE_SYNC] sync_scenario(%u), isOffline(%d)",
             sync_param.sync_scenario, offline_sync);

  // fov info
  struct ltm_sync_rt_fov_align fov_info = {0};
  MY_LOGD_IF(m_LogEn, "[LTM_SYNC_FOV] size of fov_align_info(%lu)",
             sync_param.fov_align_info.size());
  for (uint32_t i = 0; i < sync_param.v_slave_idx.size(); i++) {
    uint32_t fov_master = sync_param.master_idx;
    uint32_t fov_slave = sync_param.v_slave_idx[i];

    // fov info at offline sync will be future info,
    // need to inverse master & slave
    if (offline_sync) {
      fov_master = sync_param.v_slave_idx[i];
      fov_slave = sync_param.master_idx;
    }

    for (uint32_t j = 0; j < sync_param.fov_align_info.size(); j++) {
      const mtk::hal3a::fov_align_result& fov_align_info =
          sync_param.fov_align_info[j];
      if ((fov_align_info.master_idx == fov_master) &&
          (fov_align_info.slave_idx == fov_slave)) {
        fov_info.master_fov.sensor_index = fov_align_info.master_idx;
        fov_info.master_fov.mag_num = fov_align_info.master_mag_num;
        fov_info.master_fov.left = fov_align_info.master_PV_left;
        fov_info.master_fov.right = fov_align_info.master_PV_right;
        fov_info.master_fov.bottom = fov_align_info.master_PV_bottom;
        fov_info.master_fov.top = fov_align_info.master_PV_top;
        fov_info.master_fov.full_width = fov_align_info.master_sensor_width;
        fov_info.master_fov.full_height = fov_align_info.master_sensor_height;
        fov_info.slave_fov.sensor_index = fov_align_info.slave_idx;
        fov_info.slave_fov.mag_num = fov_align_info.slave_mag_num;
        fov_info.slave_fov.left = fov_align_info.slave_PV_left;
        fov_info.slave_fov.right = fov_align_info.slave_PV_right;
        fov_info.slave_fov.bottom = fov_align_info.slave_PV_bottom;
        fov_info.slave_fov.top = fov_align_info.slave_PV_top;
        fov_info.slave_fov.full_width = fov_align_info.slave_sensor_width;
        fov_info.slave_fov.full_height = fov_align_info.slave_sensor_height;
        MY_LOGD_IF(m_LogEn, "[LTM_SYNC_FOV][MASTER] idx(%d) mag(%d) "
            "left(%d) right(%d) bottom(%d) top(%d) width(%d) height(%d) "
            "[SLAVE] idx(%d) mag(%d) left(%d) right(%d) bottom(%d) top(%d) "
            "width(%d) height(%d)",
            fov_info.master_fov.sensor_index,
            fov_info.master_fov.mag_num,
            fov_info.master_fov.left,
            fov_info.master_fov.right,
            fov_info.master_fov.bottom,
            fov_info.master_fov.top,
            fov_info.master_fov.full_width,
            fov_info.master_fov.full_height,
            fov_info.slave_fov.sensor_index,
            fov_info.slave_fov.mag_num,
            fov_info.slave_fov.left,
            fov_info.slave_fov.right,
            fov_info.slave_fov.bottom,
            fov_info.slave_fov.top,
            fov_info.slave_fov.full_width,
            fov_info.slave_fov.full_height);
        ltm_sync_ctrl(LTM_SYNC_GET_SYNC_INFO,
            &fov_info, sizeof(ltm_sync_rt_fov_align), nullptr, 0);
      } else {
        MY_LOGE("FOV info can not found! "
            "(offline_sync:%d 3a_master:%u fov_master:%u fov_slave:%u)",
             offline_sync, sync_param.master_idx, fov_master, fov_slave);
      }
    }
  }

  // get algo out from ltm_mgr
  NSIspTuning::LtmMgr* ltm_mgr = nullptr;
  ltm_mgr = NSIspTuning::LtmMgr::getInstance(master_idx);
  if (ltm_mgr)
    ltm_mgr->getAlgoOut(&curve[master_idx]);
  for (uint32_t i = 0; i < sync_param.v_slave_idx.size(); i++) {
    ltm_mgr = NSIspTuning::LtmMgr::getInstance(sync_param.v_slave_idx[i]);
    if (ltm_mgr)
      ltm_mgr->getAlgoOut(&curve[sync_param.v_slave_idx[i]]);
  }

  count = 0;
  SET_SYNC_UNIT_ITEM_CNT(unit_in[count], -1,
                         LTM_SYNC_MAIN_IN_COMMON,
                         main_common, count);
  SET_SYNC_UNIT_ITEM_CNT(unit_in[count], master_idx,
                         LTM_SYNC_MAIN_IN_CURVE,
                         curve[master_idx], count);
  for (uint32_t i = 0; i < sync_param.v_slave_idx.size(); i++) {
    SET_SYNC_UNIT_ITEM_CNT(unit_in[count], sync_param.v_slave_idx[i],
                           LTM_SYNC_MAIN_IN_CURVE,
                           curve[sync_param.v_slave_idx[i]], count);
  }
  group_in.count = count;
  group_in.group = &unit_in[0];

  count = 0;
  SET_SYNC_UNIT_ITEM_CNT(unit_out[count], master_idx,
                         LTM_SYNC_MAIN_OUT_CURVE,
                         curve[master_idx], count);
  for (uint32_t i = 0; i < sync_param.v_slave_idx.size(); i++) {
    SET_SYNC_UNIT_ITEM_CNT(unit_out[count], sync_param.v_slave_idx[i],
                           LTM_SYNC_MAIN_OUT_CURVE,
                           curve[sync_param.v_slave_idx[i]], count);
  }
  group_out.count = count;
  group_out.group = &unit_out[0];

  fwAlgoCalculateLtmSyncMain();

  // setup algo out from ltm_sync to ltm_mgr
  for (uint32_t i = 0; i < sync_param.v_slave_idx.size(); i++) {
    MY_LOGD_IF(m_LogEn, "LTM sync from Master(%u) to Slave(%u)",
               master_idx, sync_param.v_slave_idx[i]);
    ltm_mgr = NSIspTuning::LtmMgr::getInstance(sync_param.v_slave_idx[i]);
    if (ltm_mgr) {
      ltm_mgr->setAlgoOut(&curve[sync_param.v_slave_idx[i]]);
      ltm_mgr->calculatePostProcess();
    }
  }
  return 0;
}
