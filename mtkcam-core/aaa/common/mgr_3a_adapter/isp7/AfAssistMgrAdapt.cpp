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
#define LOG_TAG "af_assist"

#include "aaa/common/mgr_3a_adapter/AfAssistMgrAdapt.h"
#include <af_assist_pdp.h>
#include <pd_stat_mgr.h>

#include <nvbuf_util.h>

#include <math.h>
#include <memory>
#include <mutex>
#include <utility>
#include <vector>

#include "mtkcam-interfaces/def/PriorityDefs.h"
#include "mtkcam-interfaces/utils/debug/Properties.h"
#include "mtkcam-interfaces/utils/std/ULog.h"
#include "mtkcam-interfaces/utils/std/common.h"

CAM_ULOG_DECLARE_MODULE_ID(MOD_PDAF_BASIC);
/******************************************************************************
 *
 ******************************************************************************/
#define MY_LOGV(fmt, arg...) CAM_ULOGMV("{ADT} " fmt, ##arg)
#define MY_LOGD(fmt, arg...) CAM_ULOGMD("{ADT} " fmt, ##arg)
#define MY_LOGI(fmt, arg...) CAM_ULOGMI("{ADT} " fmt, ##arg)
#define MY_LOGW(fmt, arg...) CAM_ULOGMW("{ADT} " fmt, ##arg)
#define MY_LOGE(fmt, arg...) CAM_ULOGME("{ADT} " fmt, ##arg)
#define MY_LOGA(fmt, arg...) CAM_ULOGMA("{ADT} " fmt, ##arg)
#define MY_LOGF(fmt, arg...) CAM_ULOGMF("{ADT} " fmt, ##arg)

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


#define PD_memcpy(dst, src, size)        \
  {                                      \
    void* ret = memcpy(dst, src, size);  \
    if (ret == 0) {                      \
      MY_LOGE("PD_memcpy ERROR\n");      \
    }                                    \
  }
#define PD_memset(ptr, value, size)      \
  {                                      \
    void* ret = memset(ptr, value, size);\
    if (ret == 0) {                      \
      MY_LOGE("PD_memset ERROR\n");      \
    }                                    \
  }

int32_t AfAssistMgrAdapt::m_log_lv = 0;
int32_t AfAssistMgrAdapt::m_log_enable = 0;

#define SENSOR_IDX_MAX_ADT (9)
static std::mutex g_lock[SENSOR_IDX_MAX_ADT];
static int32_t g_cfg_sta[SENSOR_IDX_MAX_ADT] = {0};

void AfAssistMgrAdapt::LogPrint(int32_t level,
                                const char* tag,
                                const char* str) {
  if (m_log_lv) {
    level = m_log_lv;
  }

  switch (level) {
    case 1:
      CAM_ULOGMI("{%s} %s", tag, str);
      break;
    case 2:
      CAM_ULOGMW("{%s} %s", tag, str);
      break;
    case 3:
      CAM_ULOGME("{%s} %s", tag, str);
      break;
    default:
      CAM_ULOGMD("{%s} %s", tag, str);
      break;
  }
}

int32_t AfAssistMgrAdapt::GetStaticInfo(const uint32_t idx,
                                        af_assist_static_info& static_info) {
  return 0;
}

int32_t AfAssistMgrAdapt::Init(
    const mtk_3a_init& init,
    const Mgr3AParam& mgr_param,
    mtk::hal3a::mgr3a::AfAssistInfo* const info_out) {
  auto& idx = mgr_param.comm->sensor_idx;
  auto prop = NSCam::Utils::Properties::property_get_int32(
      "vendor.mgr3a.config.afasst", 1);
  MY_LOGD("[%s:%d] idx(%d) Ver:(%s) File(%s)", __FUNCTION__, __LINE__,
      idx, IAFASSISTPARAM_VER, __FILE__);

  m_log_lv = NSCam::Utils::Properties::property_get_int32(
      "vendor.debug.af_assist.log_lv", 0);
  m_log_enable = NSCam::Utils::Properties::property_get_int32(
      "vendor.debug.af_mgr.enable", 0);

  if (prop == 1) {
    UtilFuncPtr func_ptr;
    PD_memset(&func_ptr, 0, sizeof(UtilFuncPtr));
    func_ptr.PropertyGet = NSCam::Utils::Properties::property_get_int32;
    func_ptr.PropertySet = NSCam::Utils::Properties::property_set;
    func_ptr.LogOut = LogPrint;
    func_ptr.policy = SCHED_OTHER;
    func_ptr.priority = NICE_CAMERA_STT;
    func_ptr.setThreadPriority = NSCam::Utils::setThreadPriority;
    func_ptr.getThreadPriority = NSCam::Utils::getThreadPriority;
    // struct afasst_init_ext test_data;
    af_assist_Unit units[] = {
        {0, &(func_ptr), sizeof(UtilFuncPtr)},
        // {1, &(test_data), sizeof(struct afasst_init_ext)},
    };
    af_assist_Group group = {sizeof(units) / sizeof(*units), &units[0]};
    IAfAssistMgr::GetInstance(idx).Process(AFASSIST_INIT, &group,
                                           sizeof(group));
  }

  auto& config_out = info_out->afasst_config;
  auto& Single2A = init.cal_aa.Single2A;
  auto& PDAF = init.cal_pdaf.PDAF;
  config_out.calib_data.focus_range_bits =
      Single2A.S2aAF_t.AF_dac_code_bit_depth;
  config_out.calib_data.focus_inf_pos = Single2A.S2aAf[0];
  config_out.calib_data.focus_inf_dist =
      Single2A.S2aAF_t.AF_infinite_pattern_distance;
  config_out.calib_data.focus_macro_pos = Single2A.S2aAf[1];
  config_out.calib_data.focus_macro_dist =
      Single2A.S2aAF_t.AF_Macro_pattern_distance;
  config_out.calib_data.pd_calib_data_size = PDAF.Size_of_PDAF;
  if (config_out.calib_data.pd_calib_data_size <= PD_CALIB_DATA_SIZE) {
    PD_memcpy(config_out.calib_data.pd_calib_data, PDAF.Data,
              sizeof(uint8_t) * PDAF.Size_of_PDAF);
  } else {
    MY_LOGD("[%s] PD calibration data get wrong", __FUNCTION__);
  }
  if ((config_out.calib_data.focus_range_bits < 10) ||
      (config_out.calib_data.focus_range_bits > 16)) {
    config_out.calib_data.focus_range_bits = 10;
  }

  uint32_t dev_idx =
      (idx >= SENSOR_IDX_MAX_ADT) ? (SENSOR_IDX_MAX_ADT - 1) : idx;
  g_cfg_sta[dev_idx] = 0;

  return 0;
}

int32_t AfAssistMgrAdapt::Config(
    const mtk_3a_config& config,
    const Mgr3AParam& mgr_param,
    mtk::hal3a::mgr3a::AfAssistInfo* const info_out) {
  auto& idx = mgr_param.comm->sensor_idx;
  auto& dev = mgr_param.comm->sensor_static_info_array.at(idx).dev_id;
  auto& sensor_init_dynamic_info = mgr_param.comm->sensor_init_dynamic_info;

  // subsample mode
  auto& calc_out = info_out->afasst_calc;
  calc_out.is_subsample_mode = config.is_subsample_mode;

  auto& config_out = info_out->afasst_config;
  config_out.request_id = 0;
  config_out.sensor_info.sensor_mode = config.control_config.sensor_mode;
  config_out.sensor_info.tg_width = config.tg_width;
  config_out.sensor_info.tg_height = config.tg_height;

  //
  config_out.sensor_info.sensor_id =
      mgr_param.comm->sensor_static_info_array.at(idx).info.sensorDevID;
  config_out.sensor_info.capture_width = config.tg_width;
  config_out.sensor_info.capture_height = config.tg_height;
  config_out.sensor_info.pd_support_type =
      mgr_param.comm->sensor_static_info_array.at(idx).info.PDAF_Support;

  //
  uint32_t i;
  auto& sensor_info = config_out.sensor_info;

  sensor_info.is_sensor_mode_support_pd =
      sensor_init_dynamic_info
          .by_sensor_mode_info[config.control_config.sensor_mode]
          .is_sensor_mode_support_pd;

  //
  auto& pd_blk_info =
      sensor_init_dynamic_info
          .by_sensor_mode_info[config.control_config.sensor_mode]
          .pd_blk_info;
  auto& pd_block_info = config_out.sensor_info.pd_block_info;
  pd_block_info.offset_x = pd_blk_info.i4OffsetX;
  pd_block_info.offset_y = pd_blk_info.i4OffsetY;
  pd_block_info.pitch_x = pd_blk_info.i4PitchX;
  pd_block_info.pitch_y = pd_blk_info.i4PitchY;
  pd_block_info.pair_num = pd_blk_info.i4PairNum;
  pd_block_info.sub_blk_w = pd_blk_info.i4SubBlkW;
  pd_block_info.sub_blk_h = pd_blk_info.i4SubBlkH;
  pd_block_info.mirror_flip = pd_blk_info.iMirrorFlip;
  pd_block_info.blk_num_x = pd_blk_info.i4BlockNumX;
  pd_block_info.blk_num_y = pd_blk_info.i4BlockNumY;
  pd_block_info.long_expo_first = pd_blk_info.i4LeFirst;
  for (i = 0; i < 16; i++) {
    pd_block_info.pos_L[i][0] = pd_blk_info.i4PosL[i][0];
    pd_block_info.pos_L[i][1] = pd_blk_info.i4PosL[i][1];
    pd_block_info.pos_R[i][0] = pd_blk_info.i4PosR[i][0];
    pd_block_info.pos_R[i][1] = pd_blk_info.i4PosR[i][1];
  }
  uint32_t crop_num = SENSOR_SCENARIO_ID_MAX;
  if (crop_num > MAX_PD_CROP_MODE_NUM) {
    MY_LOGW("[%s] need to exten PD crop number (%d -> %d)", __FUNCTION__,
            crop_num, MAX_PD_CROP_MODE_NUM);
    crop_num = MAX_PD_CROP_MODE_NUM;
  }
  for (i = 0; i < crop_num; i++) {
    pd_block_info.crop[i][0] = pd_blk_info.i4Crop[i][0];
    pd_block_info.crop[i][1] = pd_blk_info.i4Crop[i][1];
  }
  pd_block_info.volume_x = pd_blk_info.i4VolumeX;
  if (pd_block_info.volume_x == 0) {
    pd_block_info.volume_x = 1;
  }
  pd_block_info.volume_y = pd_blk_info.i4VolumeY;
  if (pd_block_info.volume_y == 0) {
    pd_block_info.volume_y = 1;
  }
  pd_block_info.full_raw_w = pd_blk_info.i4FullRawW;
  pd_block_info.full_raw_h = pd_blk_info.i4FullRawH;
  pd_block_info.vc_pack_num = pd_blk_info.i4VCPackNum;
  pd_block_info.mode_index = pd_blk_info.i4ModeIndex;
  pd_block_info.no_transpose = pd_blk_info.i4NoTrs;
  pd_block_info.pdaf_type = pd_blk_info.PDAF_Support;

  for (i = 0; i < 4; i++) {
    pd_block_info.map_info[i].vc_feature =
        pd_blk_info.sPDMapInfo[i].i4VCFeature;
    pd_block_info.map_info[i].pd_pattern =
        pd_blk_info.sPDMapInfo[i].i4PDPattern;
    pd_block_info.map_info[i].bin_fac_x = pd_blk_info.sPDMapInfo[i].i4BinFacX;
    pd_block_info.map_info[i].bin_fac_y = pd_blk_info.sPDMapInfo[i].i4BinFacY;
    pd_block_info.map_info[i].pd_repetition =
        pd_blk_info.sPDMapInfo[i].i4PDRepetition;
    for (uint32_t j = 0; j < 16; j++) {
      pd_block_info.map_info[i].pd_order[j] =
          pd_blk_info.sPDMapInfo[i].i4PDOrder[j];
    }
  }

  //
  auto& sensor_vc_info_v2 =
      sensor_init_dynamic_info
          .by_sensor_mode_info[config.control_config.sensor_mode]
          .vc_info_2;
  auto& pd_vc_info = config_out.sensor_info.pd_vc_info;
  auto& vc_buf_info = config_out.sensor_info.vc_buf_info;
  uint32_t pd_vc_info_num = 0;
  for (i = 0; i < sensor_vc_info_v2.vcInfo2s.size(); i++) {
    uint32_t VC_FEATURE = sensor_vc_info_v2.vcInfo2s[i].VC_FEATURE;
    if (VC_FEATURE >= VC_PDAF_MIN_NUM && VC_FEATURE < VC_PDAF_MAX_NUM) {
      auto& PDVCInfo =
          sensor_init_dynamic_info
              .by_sensor_mode_info[config.control_config.sensor_mode]
              .vc_info_2.vcInfo2s[i];
      //
      pd_vc_info[pd_vc_info_num].VC_FEATURE = PDVCInfo.VC_FEATURE;
      pd_vc_info[pd_vc_info_num].VC_ID = PDVCInfo.VC_ID;
      pd_vc_info[pd_vc_info_num].VC_DataType = PDVCInfo.VC_DataType;
      pd_vc_info[pd_vc_info_num].VC_SIZEH_PIXEL = PDVCInfo.VC_SIZEH_PIXEL;
      pd_vc_info[pd_vc_info_num].VC_SIZEV = PDVCInfo.VC_SIZEV;
      pd_vc_info[pd_vc_info_num].VC_SIZEH_BYTE = PDVCInfo.VC_SIZEH_BYTE;
      pd_vc_info[pd_vc_info_num].DT_REMAP_TO_TYPE = PDVCInfo.DT_REMAP_TO_TYPE;
      //
      vc_buf_info[pd_vc_info_num].feature = PDVCInfo.VC_FEATURE;
      vc_buf_info[pd_vc_info_num].channel_id = 0;
      if (PDVCInfo.DT_REMAP_TO_TYPE > 0) {
        pd_vc_info[pd_vc_info_num].VC_DATA_BIT =
            10 + 2 * (PDVCInfo.DT_REMAP_TO_TYPE - 1);
      } else if (PDVCInfo.VC_DataType >= 0x2B && PDVCInfo.VC_DataType <= 0x2D) {
        pd_vc_info[pd_vc_info_num].VC_DATA_BIT =
            10 + 2 * (PDVCInfo.VC_DataType - 0x2B);
      } else {
        pd_vc_info[pd_vc_info_num].VC_DATA_BIT = 10;
      }
      pd_vc_info[pd_vc_info_num].VC_VALID_BIT =
          pd_vc_info[pd_vc_info_num].VC_DATA_BIT;
      /* if (PDVCInfo.valid_bit >= 10 && PDVCInfo.valid_bit <= 16) {
        pd_vc_info[pd_vc_info_num].VC_VALID_BIT = 10;
      } */
      /* data_type : 0xABCD,
                     D : mipi_raw(0), raw(1), unpack(2) format ;
                     C : PD direction LR(0), TB(1) ;
                     B : camsv(0), pdp(1) ;
                     A : reserved
      */
      if ((PDVCInfo.DT_REMAP_TO_TYPE > 0) ||
          (PDVCInfo.VC_DataType >= 0x2B && PDVCInfo.VC_DataType <= 0x2D)) {
        if (NSCamAfAsst::EnablePDRawUnpack()) {
          vc_buf_info[pd_vc_info_num].data_type = 0x2;
        } else {
          vc_buf_info[pd_vc_info_num].data_type = 0x1;
        }
      } else {
        vc_buf_info[pd_vc_info_num].data_type = 0x0;
      }
      if (VC_FEATURE == VC_PDAF_STATS_PIX_2 ||
          VC_FEATURE == VC_PDAF_STATS_NE_PIX_2 ||
          VC_FEATURE == VC_PDAF_STATS_ME_PIX_2 ||
          VC_FEATURE == VC_PDAF_STATS_SE_PIX_2) {
        vc_buf_info[pd_vc_info_num].data_type |= 0x10;
      }
      if (VC_FEATURE == VC_PDAF_STATS_NE ||
          VC_FEATURE == VC_PDAF_STATS_NE_PIX_1 ||
          VC_FEATURE == VC_PDAF_STATS_NE_PIX_2) {
        vc_buf_info[pd_vc_info_num].exp_lv = 0;
      } else if (VC_FEATURE == VC_PDAF_STATS_ME ||
                 VC_FEATURE == VC_PDAF_STATS_ME_PIX_1 ||
                 VC_FEATURE == VC_PDAF_STATS_ME_PIX_2) {
        vc_buf_info[pd_vc_info_num].exp_lv = 1;
      } else if (VC_FEATURE == VC_PDAF_STATS_SE ||
                 VC_FEATURE == VC_PDAF_STATS_SE_PIX_1 ||
                 VC_FEATURE == VC_PDAF_STATS_SE_PIX_2) {
        vc_buf_info[pd_vc_info_num].exp_lv = 2;
      } else {
        vc_buf_info[pd_vc_info_num].exp_lv = 0;
      }
      vc_buf_info[pd_vc_info_num].width = PDVCInfo.VC_SIZEH_BYTE;
      vc_buf_info[pd_vc_info_num].height = PDVCInfo.VC_SIZEV;
      //
      pd_vc_info_num++;
    }
  }
  config_out.sensor_info.pd_vc_info_num = pd_vc_info_num;

  //
  auto& SensorCropInfo =
      sensor_init_dynamic_info
          .by_sensor_mode_info[config.control_config.sensor_mode]
          .crop_info;
  auto& sensor_crop_win_info = config_out.sensor_info.sensor_crop_win_info;
  sensor_crop_win_info.full_w = SensorCropInfo.full_w;
  sensor_crop_win_info.full_h = SensorCropInfo.full_h;
  sensor_crop_win_info.x0_offset = SensorCropInfo.x0_offset;
  sensor_crop_win_info.y0_offset = SensorCropInfo.y0_offset;
  sensor_crop_win_info.w0_size = SensorCropInfo.w0_size;
  sensor_crop_win_info.h0_size = SensorCropInfo.h0_size;
  sensor_crop_win_info.scale_w = SensorCropInfo.scale_w;
  sensor_crop_win_info.scale_h = SensorCropInfo.scale_h;
  sensor_crop_win_info.x1_offset = SensorCropInfo.x1_offset;
  sensor_crop_win_info.y1_offset = SensorCropInfo.y1_offset;
  sensor_crop_win_info.w1_size = SensorCropInfo.w1_size;
  sensor_crop_win_info.h1_size = SensorCropInfo.h1_size;
  sensor_crop_win_info.x2_tg_offset = SensorCropInfo.x2_tg_offset;
  sensor_crop_win_info.y2_tg_offset = SensorCropInfo.y2_tg_offset;
  sensor_crop_win_info.w2_tg_size = SensorCropInfo.w2_tg_size;
  sensor_crop_win_info.h2_tg_size = SensorCropInfo.h2_tg_size;

  sensor_info.sensor_pixel_clk_freq =
      sensor_init_dynamic_info
          .by_sensor_mode_info[config.control_config.sensor_mode]
          .pixel_clock;

  uint32_t sensor_period =
      sensor_init_dynamic_info
          .by_sensor_mode_info[config.control_config.sensor_mode]
          .line_length;
  sensor_info.sensor_line_length = (0x0000FFFF & sensor_period);
  sensor_info.sensor_frame_length = (0xFFFF0000 & sensor_period) >> 16;
  sensor_info.sensor_mirror_flip =
      mgr_param.comm->sensor_static_info_array.at(idx).info.Def_MirrorFlip;

  //
  config_out.tuning_info.db_key_sensor_id =
      mgr_param.comm->sensor_static_info_array.at(idx).sensor_id;
  config_out.tuning_info.db_key_action = mgr_param.db_key.eAction;
  config_out.tuning_info.db_key_project = mgr_param.db_key.eProject;
  config_out.tuning_info.db_key_sensor_mode = mgr_param.db_key.eSensorMode;
  config_out.tuning_info.db_key_custom_00 = mgr_param.db_key.eCustom;
  config_out.tuning_info.db_key_app = mgr_param.db_key.eApp;
  config_out.tuning_info.db_camera_module = mgr_param.db_key.eCameraModule;
  config_out.tuning_info.db_custom_feature = mgr_param.db_key.eCustomFeature;
  config_out.tuning_info.db_custom_feature2 = 0;
  config_out.tuning_info.db_sensor_feature = mgr_param.db_key.eSensorFeature;
  config_out.tuning_info.db_feature = mgr_param.db_key.eFeature;
  config_out.tuning_db_path = mgr_param.comm->db_path;

  auto prop = NSCam::Utils::Properties::property_get_int32(
      "vendor.mgr3a.config.afasst", 1);
  MY_LOGD("[%s:%d] idx(%d)", __FUNCTION__, __LINE__, idx);
  if (prop == 1) {
    uint32_t mutex_idx =
        (idx >= SENSOR_IDX_MAX_ADT) ? (SENSOR_IDX_MAX_ADT - 1) : idx;
    std::lock_guard<std::mutex> autoLock(g_lock[mutex_idx]);
    g_cfg_sta[mutex_idx] = 1;

    // struct afasst_cfg_ext test_data;
    af_assist_Unit units[] = {
        {0, &(info_out->afasst_config), sizeof(info_out->afasst_config)},
        // {1, &(test_data), sizeof(struct afasst_cfg_ext)},
    };
    af_assist_Group group = {sizeof(units) / sizeof(*units), &units[0]};
    IAfAssistMgr::GetInstance(idx).Process(AFASSIST_CONFIG, &group,
                                           sizeof(group));

#if 0
    uint32_t size = 0;
    uint16_t* p_register = nullptr;
    int32_t ret =
        IAfAssistMgr::GetInstance(idx).GetSensrRegSetting(&size, &p_register);

    /*
    if (ret && size) {
      if (hal_sensor.get() != nullptr) {
        hal_sensor->sendCommand(dev,
                                NSCam::SENSOR_CMD_GET_SENSOR_PDAF_REG_SETTING,
                                (intptr_t)&size, (intptr_t)&p_register, 0);
      }
    }
    */

    size = 0;
    p_register = nullptr;
    ret = IAfAssistMgr::GetInstance(idx).SetSensrRegSetting(&size, &p_register);

    /*
    if (ret && size) {
      if (hal_sensor.get() != nullptr) {
        hal_sensor->sendCommand(dev,
                                NSCam::SENSOR_CMD_SET_SENSOR_PDAF_REG_SETTING,
                                (intptr_t)&size, (intptr_t)&p_register, 0);
      }
    }
    */
#endif
  }

  return 0;
}

int32_t AfAssistMgrAdapt::LightWeightReConfig(
    const mtk_3a_config& config,
    const Mgr3AParam& mgr_param,
    mtk::hal3a::mgr3a::AfAssistInfo* const info_out) {
  auto& idx = mgr_param.comm->sensor_idx;
  MY_LOGD("[%s:%d] idx(%d)", __FUNCTION__, __LINE__, idx);
  Config(config, mgr_param, info_out);

  return 0;
}

int32_t AfAssistMgrAdapt::FastSwitchTransform(
    const mtk_3a_param& param,
    const Mgr3AParam& mgr_param,
    mtk::hal3a::mgr3a::AfAssistInfo* const info_out,
    af_assist_output_ctrl* const out) {
  auto& idx = mgr_param.comm->sensor_idx;
  MY_LOGD("[%s:%d] idx(%d) +", __FUNCTION__, __LINE__, idx);
  SetParams(param, mgr_param, info_out);
  GetInfo(mgr_param, mtk_result_event{}, out);
  MY_LOGD("[%s:%d] idx(%d) -", __FUNCTION__, __LINE__, idx);

  return 0;
}

int32_t AfAssistMgrAdapt::Start(
    const mtk_3a_start& start,
    const Mgr3AParam& mgr_param,
    mtk::hal3a::mgr3a::AfAssistInfo* const info_out) {
  auto& idx = mgr_param.comm->sensor_idx;

  auto prop = NSCam::Utils::Properties::property_get_int32(
      "vendor.mgr3a.config.afasst", 1);
  MY_LOGD("[%s:%d] idx(%d)", __FUNCTION__, __LINE__, idx);
  if (prop == 1) {
    // struct afasst_cfg_ext test_data;
    af_assist_Unit units[] = {
        // {0, &(test_data), sizeof(struct afasst_cfg_ext)},
    };
    af_assist_Group group = {sizeof(units) / sizeof(*units), &units[0]};
    IAfAssistMgr::GetInstance(idx).Process(AFASSIST_START, &group,
                                           sizeof(group));
  }

  return 0;
}

int32_t AfAssistMgrAdapt::SetParams(
    const mtk_3a_param& param,
    const Mgr3AParam& mgr_param,
    mtk::hal3a::mgr3a::AfAssistInfo* const info_out) {
  auto& idx = mgr_param.comm->sensor_idx;
  auto& config_out = info_out->afasst_config;
  auto& calc_out = info_out->afasst_calc;

  mgr_param._3a_output->afasst.ReLoadInfo();

  auto& sp_info = calc_out.sp_info;
  sp_info.gyro_data[0] = param.gyro_data.gyro[0] * 100;
  sp_info.gyro_data[1] = param.gyro_data.gyro[1] * 100;
  sp_info.gyro_data[2] = param.gyro_data.gyro[2] * 100;
  sp_info.gyro_timestamp = param.gyro_data.timestamp;
  sp_info.acce_data[0] = param.acce_data.acceleration[0] * 100;
  sp_info.acce_data[1] = param.acce_data.acceleration[1] * 100;
  sp_info.acce_data[2] = param.acce_data.acceleration[2] * 100;
  sp_info.acce_timestamp = param.acce_data.timestamp;

  // check multi-cam & master device
  calc_out.is_master_dev = -1;
  if (param.sync2a_mode > 0) {
    calc_out.is_master_dev = (param.master_idx == idx) ? 1 : 0;
  }

  // subsample mode, sync_info(1:AE,AWB), (0:AfAssist)
  calc_out.is_subsample_calc = (param.subsample_sync_info == 0) ? 1 : 0;

  // struct afasst_cfg_ext test_data;
  af_assist_Unit units[] = {
      // {0, &(test_data), sizeof(struct afasst_cfg_ext)},
  };
  af_assist_Group group = {sizeof(units) / sizeof(*units), &units[0]};
  IAfAssistMgr::GetInstance(idx).Process(AFASSIST_SET_PARAM, &group,
                                         sizeof(group));

  int32_t sensor_mode = param.fast_switch_param.sensor_mode;
  uint32_t tg_width = param.fast_switch_param.tg_size.w;
  uint32_t tg_height = param.fast_switch_param.tg_size.h;

  if (config_out.sensor_info.sensor_mode != sensor_mode) {
    struct af_assist_status_param status_param;

    PD_memset(&status_param, 0, sizeof(struct af_assist_status_param));
    af_assist_Unit units[] = {
        {0, &status_param, sizeof(status_param)},
    };
    af_assist_Group group = {sizeof(units) / sizeof(*units), &units[0]};
    IAfAssistMgr::GetInstance(idx).Process(AFASSIST_GET_PARAM, &group,
                                           sizeof(group));

    MY_LOGD(
        "[%s:%d] idx(%d) req_id(0x%lx), sensor mode (%d -> %d), config "
        "done(%d)",
        __FUNCTION__, __LINE__, idx, param.request_id,
        config_out.sensor_info.sensor_mode, sensor_mode,
        status_param.config_done);
    if (status_param.config_done == 0) {
      uint32_t i = 0;
      for (i = 0; i < 2000; i++) {
        usleep(500);
        PD_memset(&status_param, 0, sizeof(struct af_assist_status_param));
        af_assist_Unit units[] = {
            {0, &status_param, sizeof(status_param)},
        };
        af_assist_Group group = {sizeof(units) / sizeof(*units), &units[0]};
        IAfAssistMgr::GetInstance(idx).Process(AFASSIST_GET_PARAM, &group,
                                               sizeof(group));

        if (status_param.config_done != 0)
          break;
        if (i % 100 == 0) {
          MY_LOGD(
              "[%s:%d] idx(%d) req_id(0x%lx), sensor mode (%d -> %d), "
              "wait to config done(%d)",
              __FUNCTION__, __LINE__, idx, param.request_id,
              config_out.sensor_info.sensor_mode, sensor_mode,
              status_param.config_done);
        }
      }
    }
    if (status_param.config_done != 0) {
      uint32_t mutex_idx =
          (idx >= SENSOR_IDX_MAX_ADT) ? (SENSOR_IDX_MAX_ADT - 1) : idx;
      std::lock_guard<std::mutex> autoLock(g_lock[mutex_idx]);
      g_cfg_sta[mutex_idx] = 1;

      auto& dev = mgr_param.comm->sensor_static_info_array.at(idx).dev_id;
      auto& sensor_init_dynamic_info = mgr_param.comm->sensor_init_dynamic_info;

      config_out.request_id = param.request_id;
      config_out.sensor_info.sensor_mode = sensor_mode;
      config_out.sensor_info.tg_width = tg_width;
      config_out.sensor_info.tg_height = tg_height;

      //
      config_out.sensor_info.sensor_id =
          mgr_param.comm->sensor_static_info_array.at(idx).info.sensorDevID;
      config_out.sensor_info.capture_width = tg_width;
      config_out.sensor_info.capture_height = tg_height;
      config_out.sensor_info.pd_support_type =
          mgr_param.comm->sensor_static_info_array.at(idx).info.PDAF_Support;

      //
      uint32_t i;
      auto& sensor_info = config_out.sensor_info;

      sensor_info.is_sensor_mode_support_pd =
          sensor_init_dynamic_info.by_sensor_mode_info[sensor_mode]
              .is_sensor_mode_support_pd;

      //
      auto& pd_blk_info =
          sensor_init_dynamic_info.by_sensor_mode_info[sensor_mode].pd_blk_info;
      auto& pd_block_info = config_out.sensor_info.pd_block_info;
      pd_block_info.offset_x = pd_blk_info.i4OffsetX;
      pd_block_info.offset_y = pd_blk_info.i4OffsetY;
      pd_block_info.pitch_x = pd_blk_info.i4PitchX;
      pd_block_info.pitch_y = pd_blk_info.i4PitchY;
      pd_block_info.pair_num = pd_blk_info.i4PairNum;
      pd_block_info.sub_blk_w = pd_blk_info.i4SubBlkW;
      pd_block_info.sub_blk_h = pd_blk_info.i4SubBlkH;
      pd_block_info.mirror_flip = pd_blk_info.iMirrorFlip;
      pd_block_info.blk_num_x = pd_blk_info.i4BlockNumX;
      pd_block_info.blk_num_y = pd_blk_info.i4BlockNumY;
      pd_block_info.long_expo_first = pd_blk_info.i4LeFirst;
      for (i = 0; i < 16; i++) {
        pd_block_info.pos_L[i][0] = pd_blk_info.i4PosL[i][0];
        pd_block_info.pos_L[i][1] = pd_blk_info.i4PosL[i][1];
        pd_block_info.pos_R[i][0] = pd_blk_info.i4PosR[i][0];
        pd_block_info.pos_R[i][1] = pd_blk_info.i4PosR[i][1];
      }
      uint32_t crop_num = SENSOR_SCENARIO_ID_MAX;
      if (crop_num > MAX_PD_CROP_MODE_NUM) {
        MY_LOGW("[%s] need to exten PD crop number (%d -> %d)", __FUNCTION__,
                crop_num, MAX_PD_CROP_MODE_NUM);
        crop_num = MAX_PD_CROP_MODE_NUM;
      }
      for (i = 0; i < crop_num; i++) {
        pd_block_info.crop[i][0] = pd_blk_info.i4Crop[i][0];
        pd_block_info.crop[i][1] = pd_blk_info.i4Crop[i][1];
      }
      pd_block_info.volume_x = pd_blk_info.i4VolumeX;
      if (pd_block_info.volume_x == 0) {
        pd_block_info.volume_x = 1;
      }
      pd_block_info.volume_y = pd_blk_info.i4VolumeY;
      if (pd_block_info.volume_y == 0) {
        pd_block_info.volume_y = 1;
      }
      pd_block_info.full_raw_w = pd_blk_info.i4FullRawW;
      pd_block_info.full_raw_h = pd_blk_info.i4FullRawH;
      pd_block_info.vc_pack_num = pd_blk_info.i4VCPackNum;
      pd_block_info.mode_index = pd_blk_info.i4ModeIndex;
      pd_block_info.no_transpose = pd_blk_info.i4NoTrs;
      pd_block_info.pdaf_type = pd_blk_info.PDAF_Support;

      for (i = 0; i < 4; i++) {
        pd_block_info.map_info[i].vc_feature =
            pd_blk_info.sPDMapInfo[i].i4VCFeature;
        pd_block_info.map_info[i].pd_pattern =
            pd_blk_info.sPDMapInfo[i].i4PDPattern;
        pd_block_info.map_info[i].bin_fac_x =
            pd_blk_info.sPDMapInfo[i].i4BinFacX;
        pd_block_info.map_info[i].bin_fac_y =
            pd_blk_info.sPDMapInfo[i].i4BinFacY;
        pd_block_info.map_info[i].pd_repetition =
            pd_blk_info.sPDMapInfo[i].i4PDRepetition;
        for (uint32_t j = 0; j < 16; j++) {
          pd_block_info.map_info[i].pd_order[j] =
              pd_blk_info.sPDMapInfo[i].i4PDOrder[j];
        }
      }

      //
      auto& sensor_vc_info_v2 =
          sensor_init_dynamic_info.by_sensor_mode_info[sensor_mode].vc_info_2;
      auto& pd_vc_info = config_out.sensor_info.pd_vc_info;
      auto& vc_buf_info = config_out.sensor_info.vc_buf_info;
      uint32_t pd_vc_info_num = 0;
      for (i = 0; i < sensor_vc_info_v2.vcInfo2s.size(); i++) {
        uint32_t VC_FEATURE = sensor_vc_info_v2.vcInfo2s[i].VC_FEATURE;
        if (VC_FEATURE >= VC_PDAF_MIN_NUM && VC_FEATURE < VC_PDAF_MAX_NUM) {
          auto& PDVCInfo =
              sensor_init_dynamic_info.by_sensor_mode_info[sensor_mode]
                  .vc_info_2.vcInfo2s[i];
          pd_vc_info[pd_vc_info_num].VC_FEATURE = PDVCInfo.VC_FEATURE;
          pd_vc_info[pd_vc_info_num].VC_ID = PDVCInfo.VC_ID;
          pd_vc_info[pd_vc_info_num].VC_DataType = PDVCInfo.VC_DataType;
          pd_vc_info[pd_vc_info_num].VC_SIZEH_PIXEL = PDVCInfo.VC_SIZEH_PIXEL;
          pd_vc_info[pd_vc_info_num].VC_SIZEV = PDVCInfo.VC_SIZEV;
          pd_vc_info[pd_vc_info_num].VC_SIZEH_BYTE = PDVCInfo.VC_SIZEH_BYTE;
          pd_vc_info[pd_vc_info_num].DT_REMAP_TO_TYPE =
              PDVCInfo.DT_REMAP_TO_TYPE;
          //
          vc_buf_info[pd_vc_info_num].feature = PDVCInfo.VC_FEATURE;
          vc_buf_info[pd_vc_info_num].channel_id = 0;
          if (PDVCInfo.DT_REMAP_TO_TYPE > 0) {
            pd_vc_info[pd_vc_info_num].VC_DATA_BIT =
                10 + 2 * (PDVCInfo.DT_REMAP_TO_TYPE - 1);
          } else if (PDVCInfo.VC_DataType >= 0x2B &&
                     PDVCInfo.VC_DataType <= 0x2D) {
            pd_vc_info[pd_vc_info_num].VC_DATA_BIT =
                10 + 2 * (PDVCInfo.VC_DataType - 0x2B);
          } else {
            pd_vc_info[pd_vc_info_num].VC_DATA_BIT = 10;
          }
          pd_vc_info[pd_vc_info_num].VC_VALID_BIT =
              pd_vc_info[pd_vc_info_num].VC_DATA_BIT;
          /* if (PDVCInfo.valid_bit >= 10 && PDVCInfo.valid_bit <= 16) {
            pd_vc_info[pd_vc_info_num].VC_VALID_BIT = 10;
          } */
          /* data_type : 0xABCD,
                         D : mipi_raw(0), raw(1), unpack(2) format ;
                         C : PD direction LR(0), TB(1) ;
                         B : camsv(0), pdp(1) ;
                         A : reserved
          */
          if ((PDVCInfo.DT_REMAP_TO_TYPE > 0) ||
              (PDVCInfo.VC_DataType >= 0x2B && PDVCInfo.VC_DataType <= 0x2D)) {
            if (NSCamAfAsst::EnablePDRawUnpack()) {
              vc_buf_info[pd_vc_info_num].data_type = 0x2;
            } else {
              vc_buf_info[pd_vc_info_num].data_type = 0x1;
            }
          } else {
            vc_buf_info[pd_vc_info_num].data_type = 0x0;
          }
          if (VC_FEATURE == VC_PDAF_STATS_PIX_2 ||
              VC_FEATURE == VC_PDAF_STATS_NE_PIX_2 ||
              VC_FEATURE == VC_PDAF_STATS_ME_PIX_2 ||
              VC_FEATURE == VC_PDAF_STATS_SE_PIX_2) {
            vc_buf_info[pd_vc_info_num].data_type |= 0x10;
          }
          if (VC_FEATURE == VC_PDAF_STATS_NE ||
              VC_FEATURE == VC_PDAF_STATS_NE_PIX_1 ||
              VC_FEATURE == VC_PDAF_STATS_NE_PIX_2) {
            vc_buf_info[pd_vc_info_num].exp_lv = 0;
          } else if (VC_FEATURE == VC_PDAF_STATS_ME ||
                     VC_FEATURE == VC_PDAF_STATS_ME_PIX_1 ||
                     VC_FEATURE == VC_PDAF_STATS_ME_PIX_2) {
            vc_buf_info[pd_vc_info_num].exp_lv = 1;
          } else if (VC_FEATURE == VC_PDAF_STATS_SE ||
                     VC_FEATURE == VC_PDAF_STATS_SE_PIX_1 ||
                     VC_FEATURE == VC_PDAF_STATS_SE_PIX_2) {
            vc_buf_info[pd_vc_info_num].exp_lv = 2;
          } else {
            vc_buf_info[pd_vc_info_num].exp_lv = 0;
          }
          vc_buf_info[pd_vc_info_num].width = PDVCInfo.VC_SIZEH_BYTE;
          vc_buf_info[pd_vc_info_num].height = PDVCInfo.VC_SIZEV;
          pd_vc_info_num++;
        }
      }
      config_out.sensor_info.pd_vc_info_num = pd_vc_info_num;

      //
      auto& SensorCropInfo =
          sensor_init_dynamic_info.by_sensor_mode_info[sensor_mode].crop_info;
      auto& sensor_crop_win_info = config_out.sensor_info.sensor_crop_win_info;
      sensor_crop_win_info.full_w = SensorCropInfo.full_w;
      sensor_crop_win_info.full_h = SensorCropInfo.full_h;
      sensor_crop_win_info.x0_offset = SensorCropInfo.x0_offset;
      sensor_crop_win_info.y0_offset = SensorCropInfo.y0_offset;
      sensor_crop_win_info.w0_size = SensorCropInfo.w0_size;
      sensor_crop_win_info.h0_size = SensorCropInfo.h0_size;
      sensor_crop_win_info.scale_w = SensorCropInfo.scale_w;
      sensor_crop_win_info.scale_h = SensorCropInfo.scale_h;
      sensor_crop_win_info.x1_offset = SensorCropInfo.x1_offset;
      sensor_crop_win_info.y1_offset = SensorCropInfo.y1_offset;
      sensor_crop_win_info.w1_size = SensorCropInfo.w1_size;
      sensor_crop_win_info.h1_size = SensorCropInfo.h1_size;
      sensor_crop_win_info.x2_tg_offset = SensorCropInfo.x2_tg_offset;
      sensor_crop_win_info.y2_tg_offset = SensorCropInfo.y2_tg_offset;
      sensor_crop_win_info.w2_tg_size = SensorCropInfo.w2_tg_size;
      sensor_crop_win_info.h2_tg_size = SensorCropInfo.h2_tg_size;

      sensor_info.sensor_pixel_clk_freq =
          sensor_init_dynamic_info.by_sensor_mode_info[sensor_mode].pixel_clock;

      uint32_t sensor_period =
          sensor_init_dynamic_info.by_sensor_mode_info[sensor_mode].line_length;
      sensor_info.sensor_line_length = (0x0000FFFF & sensor_period);
      sensor_info.sensor_frame_length = (0xFFFF0000 & sensor_period) >> 16;
      sensor_info.sensor_mirror_flip =
          mgr_param.comm->sensor_static_info_array.at(idx).info.Def_MirrorFlip;

      //
      config_out.tuning_info.db_key_sensor_id =
          mgr_param.comm->sensor_static_info_array.at(idx).sensor_id;
      config_out.tuning_info.db_key_action = mgr_param.db_key.eAction;
      config_out.tuning_info.db_key_project = mgr_param.db_key.eProject;
      config_out.tuning_info.db_key_sensor_mode = mgr_param.db_key.eSensorMode;
      config_out.tuning_info.db_key_custom_00 = mgr_param.db_key.eCustom;
      config_out.tuning_info.db_key_app = mgr_param.db_key.eApp;
      config_out.tuning_info.db_camera_module = mgr_param.db_key.eCameraModule;
      config_out.tuning_info.db_custom_feature =
          mgr_param.db_key.eCustomFeature;
      config_out.tuning_info.db_custom_feature2 =
          mgr_param.db_key.eCustomFeature2;
      config_out.tuning_info.db_sensor_feature =
          mgr_param.db_key.eSensorFeature;
      config_out.tuning_info.db_feature = mgr_param.db_key.eFeature;
      config_out.tuning_db_path = mgr_param.comm->db_path;

      MY_LOGD("[%s:%d] idx(%d) reconfig", __FUNCTION__, __LINE__, idx);
      // struct afasst_cfg_ext test_data;
      af_assist_Unit units[] = {
          {0, &(info_out->afasst_config), sizeof(info_out->afasst_config)},
          // {1, &(test_data), sizeof(struct afasst_cfg_ext)},
      };
      af_assist_Group group = {sizeof(units) / sizeof(*units), &units[0]};
      IAfAssistMgr::GetInstance(idx).Process(AFASSIST_CONFIG, &group,
                                             sizeof(group));
    }
  }

  return 0;
}

int32_t AfAssistMgrAdapt::Calculate(
    const mtk_3a_request& request,
    const Mgr3AParam& mgr_param,
    mtk::hal3a::mgr3a::AfAssistInfo* const info_out) {
  auto& idx = mgr_param.comm->sensor_idx;
  auto& config_out = info_out->afasst_config;
  auto& calc_out = info_out->afasst_calc;
  auto log_prop = NSCam::Utils::Properties::property_get_int32(
      "vendor.mgr3a.config.afasst_log", 0);

  auto& pd_data = calc_out.pd_data;
  pd_data.pd_stat_num = 0;

  pd_data.magic_number = request.buf_info.request_id;
  pd_data.timestamp = request.buf_info.sof_timestamp * 1000;
  pd_data.drv_frame_id = request.buf_info.driver_frame_id;

  uint32_t pd_stat_num = 0;
  if (request.stt_buf.buf && (request.stt_buf.buf->pde_stats_enabled == 1)) {
    pd_data.pd_stat[pd_stat_num].stat_type = 2;
    pd_data.pd_stat[pd_stat_num].w =
        request.stt_buf.buf->pde_stats.stats_src.width;
    pd_data.pd_stat[pd_stat_num].h =
        request.stt_buf.buf->pde_stats.stats_src.height;
    pd_data.pd_stat[pd_stat_num].raw_h =
        request.stt_buf.buf->pde_stats.stats_src.height;
    pd_data.pd_stat[pd_stat_num].stride = request.stt_buf.buf->pde_stats.stride;
    auto& pdo_buf = request.stt_buf.buf->pde_stats.pdo_buf;
    pd_data.pd_stat[pd_stat_num].size =
        request.stt_buf.buf->pde_stats.stride *
        request.stt_buf.buf->pde_stats.stats_src.height;
    pd_data.pd_stat[pd_stat_num].fd = -1;
    pd_data.pd_stat[pd_stat_num].raw_data = reinterpret_cast<const void*>(
        reinterpret_cast<const uint8_t*>(request.stt_buf.buf) +
        pdo_buf.offset / sizeof(uint8_t));
    pd_data.pd_stat[pd_stat_num].vc_feature = 0;

    MY_LOGD_IF(m_log_enable,
               "[%s:%d] idx(%d) req_id(0x%lx) stt_id(0x%x) PDO : "
               "pd_stats_enabled(%d), width(%d), "
               "height(%d), stride(%d)",
               __FUNCTION__, __LINE__, idx, mgr_param.request_id,
               pd_data.magic_number, request.stt_buf.buf->pde_stats_enabled,
               request.stt_buf.buf->pde_stats.stats_src.width,
               request.stt_buf.buf->pde_stats.stats_src.height,
               request.stt_buf.buf->pde_stats.stride);

    auto raw_prop = NSCam::Utils::Properties::property_get_int32(
        "vendor.pd_hw.dump.enable", 0);

    if (raw_prop != 0) {
      char file_name[256];
      FILE* fp = nullptr;
      int len = 0;

      len = snprintf(file_name, sizeof(file_name),
                     "/data/vendor/pdo/"
                     "#%05d_%llu_va_0x%p_size_0x%x_stride_0x%x_w_%d_h_%d_vc_%"
                     "d_pdo.raw",
                     pd_data.magic_number, pd_data.timestamp,
                     pd_data.pd_stat[pd_stat_num].raw_data,
                     pd_data.pd_stat[pd_stat_num].size,
                     pd_data.pd_stat[pd_stat_num].stride,
                     pd_data.pd_stat[pd_stat_num].w,
                     pd_data.pd_stat[pd_stat_num].h, 0);
      if (len > 0) {
        fp = fopen(file_name, "w");
      }
      if (fp) {
        MY_LOGD("[%s:%d] dump raw : %s", __FUNCTION__, __LINE__, file_name);
        int ret_chk = fwrite(pd_data.pd_stat[pd_stat_num].raw_data, 1,
                             pd_data.pd_stat[pd_stat_num].size, fp);
        if (ret_chk < 0)
          MY_LOGE("[%s] fwrite fail !!", __FUNCTION__);
        ret_chk = fclose(fp);
        if (ret_chk < 0)
          MY_LOGE("[%s] fclose fail !!", __FUNCTION__);
      } else {
        MY_LOGD("[%s:%d] dump raw fail !!", __FUNCTION__, __LINE__);
      }
    }
    pd_stat_num++;
  }
  for (uint32_t i = 0; i < MAX_VC_INFO_CNT; i++) {
    if (request.multi_camsv_buf[i].buf) {
      uint32_t vc_feature = request.multi_camsv_buf[i].feature_type;

      if (vc_feature >= VC_PDAF_MIN_NUM && vc_feature < VC_PDAF_MAX_NUM) {
        int32_t data_valid = 1;
        if (request.multi_camsv_buf[i].buf->pd_stats_enabled != 1 ||
            request.multi_camsv_buf[i].buf->pd_stats.stats_src.width == 0 ||
            request.multi_camsv_buf[i].buf->pd_stats.stats_src.height == 0 ||
            request.multi_camsv_buf[i].buf->pd_stats.stride == 0) {
          data_valid = 0;
        }

        MY_LOGD_IF(m_log_enable,
                   "[%s:%d] idx(%d) req_id(0x%lx) stt_id(0x%x) Camsv : vc(%d), "
                   "pd_stats_enabled(%d), width(%d), "
                   "height(%d), stride(%d)",
                   __FUNCTION__, __LINE__, idx, mgr_param.request_id,
                   pd_data.magic_number, vc_feature,
                   request.multi_camsv_buf[i].buf->pd_stats_enabled,
                   request.multi_camsv_buf[i].buf->pd_stats.stats_src.width,
                   request.multi_camsv_buf[i].buf->pd_stats.stats_src.height,
                   request.multi_camsv_buf[i].buf->pd_stats.stride);

        if (data_valid) {
          pd_data.pd_stat[pd_stat_num].stat_type = 0;
          pd_data.pd_stat[pd_stat_num].w =
              request.multi_camsv_buf[i].buf->pd_stats.stats_src.width;
          pd_data.pd_stat[pd_stat_num].h =
              request.multi_camsv_buf[i].buf->pd_stats.stats_src.height;
          pd_data.pd_stat[pd_stat_num].raw_h =
              request.multi_camsv_buf[i].buf->pd_stats.stats_src.height;
          pd_data.pd_stat[pd_stat_num].stride =
              request.multi_camsv_buf[i].buf->pd_stats.stride;
          auto& pdo_buf = request.multi_camsv_buf[i].buf->pd_stats.pdo_buf;
          pd_data.pd_stat[pd_stat_num].size = pdo_buf.size;
          pd_data.pd_stat[pd_stat_num].fd = -1;
          pd_data.pd_stat[pd_stat_num].raw_data = reinterpret_cast<const void*>(
              reinterpret_cast<const uint8_t*>(request.multi_camsv_buf[i].buf) +
              pdo_buf.offset / sizeof(uint8_t));
          pd_data.pd_stat[pd_stat_num].vc_feature = vc_feature;

          if (log_prop) {
            const uint32_t* pd_raw_data = reinterpret_cast<const uint32_t*>(
                pd_data.pd_stat[pd_stat_num].raw_data);

            MY_LOGD("[%s:%d] idx(%d) Camsv : vc(%d), raw_data:0x%x/0x%x/0x%x",
                    __FUNCTION__, __LINE__, idx, vc_feature, pd_raw_data[0],
                    pd_raw_data[1], pd_raw_data[2]);
          }

          auto raw_prop = NSCam::Utils::Properties::property_get_int32(
              "vendor.pd_hw.dump.enable", 0);

          if (raw_prop != 0) {
            char file_name[256];
            FILE* fp = nullptr;
            int len = 0;

            len = snprintf(
                file_name, sizeof(file_name),
                "/data/vendor/pdo/"
                "#%05d_%llu_%d_va_0x%p_size_0x%x_stride_0x%x_w_%d_h_%d_vc_%"
                "d_camsv.raw",
                pd_data.magic_number, pd_data.timestamp, i,
                pd_data.pd_stat[pd_stat_num].raw_data,
                pd_data.pd_stat[pd_stat_num].size,
                pd_data.pd_stat[pd_stat_num].stride,
                pd_data.pd_stat[pd_stat_num].w, pd_data.pd_stat[pd_stat_num].h,
                vc_feature);
            if (len > 0) {
              fp = fopen(file_name, "w");
            }
            if (fp) {
              MY_LOGD("[%s:%d] dump raw : %s", __FUNCTION__, __LINE__,
                      file_name);
              int ret_chk = fwrite(pd_data.pd_stat[pd_stat_num].raw_data, 1,
                                   pd_data.pd_stat[pd_stat_num].size, fp);
              if (ret_chk < 0)
                MY_LOGE("[%s] fwrite fail !!", __FUNCTION__);
              ret_chk = fclose(fp);
              if (ret_chk < 0)
                MY_LOGE("[%s] fclose fail !!", __FUNCTION__);
            } else {
              MY_LOGD("[%s:%d] dump raw fail !!", __FUNCTION__, __LINE__);
            }
          }
          pd_stat_num++;
        }
      }
    }
    if (request.multi_mraw_buf[i].buf) {
      uint32_t vc_feature = request.multi_mraw_buf[i].feature_type;

      if (vc_feature >= VC_PDAF_MIN_NUM && vc_feature < VC_PDAF_MAX_NUM) {
        int32_t data_valid = 1;
        if (request.multi_mraw_buf[i].buf->pdp_0_stats_enabled != 1 ||
            request.multi_mraw_buf[i].buf->pdp_1_stats_enabled != 1 ||
            request.multi_mraw_buf[i].buf->cpi_stats_enabled != 1 ||
            request.multi_mraw_buf[i].buf->pdp_0_stats.stats_src.width == 0 ||
            request.multi_mraw_buf[i].buf->pdp_0_stats.stats_src.height == 0 ||
            request.multi_mraw_buf[i].buf->pdp_0_stats.stride == 0 ||
            request.multi_mraw_buf[i].buf->pdp_1_stats.stats_src.width == 0 ||
            request.multi_mraw_buf[i].buf->pdp_1_stats.stats_src.height == 0 ||
            request.multi_mraw_buf[i].buf->pdp_1_stats.stride == 0 ||
            request.multi_mraw_buf[i].buf->cpi_stats.stats_src.width == 0 ||
            request.multi_mraw_buf[i].buf->cpi_stats.stats_src.height == 0 ||
            request.multi_mraw_buf[i].buf->cpi_stats.stride == 0) {
          data_valid = 0;
        }

        MY_LOGD_IF(m_log_enable,
                   "[%s:%d] idx(%d) req_id(0x%lx) stt_id(0x%x) Mraw : vc(%d), "
                   "va(%p), fd(%d), enabled(%d, %d, %d), "
                   "pdp0(%d/%d/%d/%d/%d), "
                   "pdp1(%d/%d/%d/%d/%d), cpi(%d/%d/%d/%d/%d)",
                   __FUNCTION__, __LINE__, idx, mgr_param.request_id,
                   pd_data.magic_number, vc_feature,
                   request.multi_mraw_buf[i].buf,
                   request.multi_mraw_buf[i].fd,
                   request.multi_mraw_buf[i].buf->pdp_0_stats_enabled,
                   request.multi_mraw_buf[i].buf->pdp_1_stats_enabled,
                   request.multi_mraw_buf[i].buf->cpi_stats_enabled,
                   request.multi_mraw_buf[i].buf->pdp_0_stats.stats_src.width,
                   request.multi_mraw_buf[i].buf->pdp_0_stats.stats_src.height,
                   request.multi_mraw_buf[i].buf->pdp_0_stats.stride,
                   request.multi_mraw_buf[i].buf->pdp_0_stats.pdo_buf.size,
                   request.multi_mraw_buf[i].buf->pdp_0_stats.pdo_buf.offset,
                   request.multi_mraw_buf[i].buf->pdp_1_stats.stats_src.width,
                   request.multi_mraw_buf[i].buf->pdp_1_stats.stats_src.height,
                   request.multi_mraw_buf[i].buf->pdp_1_stats.stride,
                   request.multi_mraw_buf[i].buf->pdp_1_stats.pdo_buf.size,
                   request.multi_mraw_buf[i].buf->pdp_1_stats.pdo_buf.offset,
                   request.multi_mraw_buf[i].buf->cpi_stats.stats_src.width,
                   request.multi_mraw_buf[i].buf->cpi_stats.stats_src.height,
                   request.multi_mraw_buf[i].buf->cpi_stats.stride,
                   request.multi_mraw_buf[i].buf->cpi_stats.cpio_buf.size,
                   request.multi_mraw_buf[i].buf->cpi_stats.cpio_buf.offset);

        if (data_valid) {
          double cpi_h_tmp =
              (static_cast<double>(
                   request.multi_mraw_buf[i].buf->cpi_stats.cpio_buf.size) /
               static_cast<double>(
                   request.multi_mraw_buf[i].buf->pdp_0_stats.stride));
          int32_t cpi_stats_height = ceil(cpi_h_tmp);
          pd_data.pd_stat[pd_stat_num].stat_type = 1;
          pd_data.pd_stat[pd_stat_num].w =
              request.multi_mraw_buf[i].buf->pdp_0_stats.stats_src.width;
          pd_data.pd_stat[pd_stat_num].h =
              request.multi_mraw_buf[i].buf->pdp_0_stats.stats_src.height +
              request.multi_mraw_buf[i].buf->pdp_1_stats.stats_src.height +
              cpi_stats_height;
          pd_data.pd_stat[pd_stat_num].raw_h =
              request.multi_mraw_buf[i].buf->pdp_0_stats.stats_src.height;
          pd_data.pd_stat[pd_stat_num].stride =
              request.multi_mraw_buf[i].buf->pdp_0_stats.stride;
          auto& pdo_buf = request.multi_mraw_buf[i].buf->pdp_0_stats.pdo_buf;
          uint32_t mraw_size =
              request.multi_mraw_buf[i].buf->pdp_0_stats.pdo_buf.size +
              request.multi_mraw_buf[i].buf->pdp_1_stats.pdo_buf.size +
              request.multi_mraw_buf[i].buf->cpi_stats.cpio_buf.size;
          pd_data.pd_stat[pd_stat_num].size = mraw_size;
          pd_data.pd_stat[pd_stat_num].fd = request.multi_mraw_buf[i].fd;
          pd_data.pd_stat[pd_stat_num].raw_data = reinterpret_cast<const void*>(
              reinterpret_cast<const uint8_t*>(request.multi_mraw_buf[i].buf) +
              pdo_buf.offset / sizeof(uint8_t));
          pd_data.pd_stat[pd_stat_num].vc_feature = vc_feature;

          if (log_prop) {
            const uint32_t* pd_raw_data = reinterpret_cast<const uint32_t*>(
                pd_data.pd_stat[pd_stat_num].raw_data);

            MY_LOGD("[%s:%d] idx(%d) Mraw : vc(%d), raw_data:0x%x/0x%x/0x%x",
                    __FUNCTION__, __LINE__, idx, vc_feature, pd_raw_data[0],
                    pd_raw_data[1], pd_raw_data[2]);
          }

          auto raw_prop = NSCam::Utils::Properties::property_get_int32(
              "vendor.pd_hw.dump.enable", 0);

          if (raw_prop != 0) {
            char file_name[256];
            FILE* fp = nullptr;
            int len = 0;

            len = snprintf(
                file_name, sizeof(file_name),
                "/data/vendor/pdo/"
                "#%05d_%llu_%d_va_0x%p_size_0x%x_stride_0x%x_w_%d_h_%d_vc_%"
                "d_mraw.raw",
                pd_data.magic_number, pd_data.timestamp, i,
                pd_data.pd_stat[pd_stat_num].raw_data,
                pd_data.pd_stat[pd_stat_num].size,
                pd_data.pd_stat[pd_stat_num].stride,
                pd_data.pd_stat[pd_stat_num].w, pd_data.pd_stat[pd_stat_num].h,
                vc_feature);
            if (len > 0) {
              fp = fopen(file_name, "w");
            }
            if (fp) {
              MY_LOGD("[%s:%d] dump raw : %s", __FUNCTION__, __LINE__,
                      file_name);
              int ret_chk = fwrite(pd_data.pd_stat[pd_stat_num].raw_data, 1,
                                   pd_data.pd_stat[pd_stat_num].size, fp);
              if (ret_chk < 0)
                MY_LOGE("[%s] fwrite fail !!", __FUNCTION__);
              ret_chk = fclose(fp);
              if (ret_chk < 0)
                MY_LOGE("[%s] fclose fail !!", __FUNCTION__);
            } else {
              MY_LOGD("[%s:%d] dump raw fail !!", __FUNCTION__, __LINE__);
            }
          }
          pd_stat_num++;
        }
      }
    }
  }
  pd_data.pd_stat_num = pd_stat_num;

  auto& lens_info = calc_out.lens_info;
  lens_info.focus_pos = request.focus_info.focus_position;
  lens_info.timestamp = request.focus_info.moving_timestamp;
  lens_info.prev_focus_pos =
      request.focus_info.previous_focus_position;
  lens_info.prev_timestamp = request.focus_info.previous_moving_timestamp;

  auto& tof_info = calc_out.tof_info;
  tof_info.is_tof_supported = request.tof_info.is_tof_supported;
  tof_info.num_of_rows = request.tof_info.num_of_rows;
  tof_info.num_of_cols = request.tof_info.num_of_cols;
  uint32_t num_of_tof = tof_info.num_of_rows * tof_info.num_of_cols;
  if (num_of_tof > NUMBER_OF_MAX_TOF_DATA) {
    MY_LOGE("[%s] idx(%d), TOF data too much (%d)", __FUNCTION__, idx,
            num_of_tof);
    num_of_tof = NUMBER_OF_MAX_TOF_DATA;
    tof_info.num_of_cols = num_of_tof / tof_info.num_of_rows;
  }
  for (uint32_t i = 0; i < num_of_tof; i++) {
    tof_info.ranging_distance[i] = request.tof_info.ranging_distance[i];
    tof_info.dmax_distance[i] = request.tof_info.dmax_distance[i];
    tof_info.error_status[i] = request.tof_info.error_status[i];
  }
  tof_info.maximal_distance = request.tof_info.maximal_distance;
  tof_info.timestamp = request.tof_info.timestamp;

  uint64_t id = 0;
  af_output_ctrl::Value af_out = {};
  auto ret = mgr_param._3a_output->af.ReadLast(id, af_out);
  if (ret != 0) {
    MY_LOGE("[%s:%d] Fail to get AF last data!", __FUNCTION__, __LINE__);
    return 0;
  }
  auto& af_info = calc_out.af_info;
  const af_output_info* af_out_info =
      reinterpret_cast<const af_output_info*>(af_out.sp_vec->data());
  af_info.frame_number = af_out_info->frame_number;
  af_info.afasst_roi_num = af_out_info->afasst_roi_num;
  PD_memcpy(af_info.afasst_roi_info, af_out_info->afasst_roi_info,
            sizeof(struct pd_roi_info) * af_info.afasst_roi_num);
  PD_memcpy(&af_info.afasst_fixed_roi, &af_out_info->afasst_fixed_roi,
            sizeof(struct pd_fixed_roi));
  PD_memcpy(&af_info.dbg_info, &af_out_info->afasst_dbg_info,
            sizeof(struct af_assist_debug_info));
  af_info.gmv_x = af_out_info->gmv_x;
  af_info.gmv_y = af_out_info->gmv_y;
  af_info.gmv_conf_x = af_out_info->gmv_conf_x;
  af_info.gmv_conf_y = af_out_info->gmv_conf_y;
  af_info.gmv_max = af_out_info->gmv_max;
  af_info.search_range_inf = (af_out_info->search_range_inf == 0)
                                 ? af_out_info->ref_dac_min
                                 : af_out_info->search_range_inf;
  af_info.search_range_mac = (af_out_info->search_range_mac == 0)
                                 ? af_out_info->ref_dac_max
                                 : af_out_info->search_range_mac;
  af_info.is_af_search = af_out_info->is_af_search;
  af_info.fv = af_out_info->res_focus_value;
  af_info.afasst_fd_info.x = af_out_info->afasst_fdinfo_x;
  af_info.afasst_fd_info.y = af_out_info->afasst_fdinfo_y;
  af_info.afasst_fd_info.width = af_out_info->afasst_fdinfo_w;
  af_info.afasst_fd_info.height = af_out_info->afasst_fdinfo_h;
  af_info.afasst_fd_info.rip = af_out_info->afasst_fdinfo_rip;

  ae_output_ctrl::Value ae_out = {};
  ret = mgr_param._3a_output->ae.ReadLast(id, ae_out);
  if (ret != 0) {
    MY_LOGE("[%s:%d] Fail to get AE last data!", __FUNCTION__, __LINE__);
    return 0;
  }
  auto& ae_info = calc_out.ae_info;
  const ae_output_info* ae_out_info =
      reinterpret_cast<const ae_output_info*>(ae_out.sp_vec->data());
  ae_info.exposure_level = 0;  // LE, NE, SE, ...
  ae_info.afe_gain = ae_out_info->ae_exp_table.table[AE_EXP_MODE_NE_T].afe_gain;
  ae_info.iso = ae_out_info->ae_exp_table.table[AE_EXP_MODE_NE_T].iso;
  ae_info.is_ae_stable = ae_out_info->ae_output_isp_info.bAEStable;
  ae_info.exposure_time =
      ae_out_info->ae_exp_table.table[AE_EXP_MODE_NE_T].exposure_ns;
  ae_info.lv = ae_out_info->ae_output_isp_info.i4LightValue_x10;
  ae_info.frame_rate = ae_out_info->ae_update_info.u2FrameRate_x10;

  calc_out.tuning_info.db_key_sensor_id =
      mgr_param.comm->sensor_static_info_array.at(idx).sensor_id;
  calc_out.tuning_info.db_key_action = mgr_param.db_key.eAction;
  calc_out.tuning_info.db_key_project = mgr_param.db_key.eProject;
  calc_out.tuning_info.db_key_sensor_mode = mgr_param.db_key.eSensorMode;
  calc_out.tuning_info.db_key_custom_00 = mgr_param.db_key.eCustom;
  calc_out.tuning_info.db_key_app = mgr_param.db_key.eApp;
  calc_out.tuning_info.db_camera_module = mgr_param.db_key.eCameraModule;
  calc_out.tuning_info.db_custom_feature = mgr_param.db_key.eCustomFeature;
  calc_out.tuning_info.db_custom_feature2 = mgr_param.db_key.eCustomFeature2;
  calc_out.tuning_info.db_sensor_feature = mgr_param.db_key.eSensorFeature;
  calc_out.tuning_info.db_feature = mgr_param.db_key.eFeature;

  // AI Seg
  auto aiseg_en = NSCam::Utils::Properties::property_get_int32(
      "vendor.debug.afassist.aiseg.enable", 1);
  auto& aiseg_info = calc_out.aiseg_info;
  if (aiseg_en) {
    const aiseg_output_t& aiseg = mgr_param.aiseg.aiseg_output;
    auto map_ptr = reinterpret_cast<const aiseg_map_t*>(aiseg.map_ptr.get());
    if (aiseg.is_enabled == 0 || NULL == map_ptr) {
      MY_LOGD_IF(log_prop, "[%s:%d] not enable af_aiseg =%d, map_ptr(%p)\n",
                 __FUNCTION__, __LINE__, aiseg.is_enabled, map_ptr);
      aiseg_info.enable_status = 0;
      aiseg_info.request_id = 0;
      aiseg_info.semantic_addr = nullptr;
      aiseg_info.person_addr = nullptr;
    } else {
      aiseg_info.enable_status = aiseg.is_enabled;
      aiseg_info.request_id = aiseg.request_id;
      aiseg_info.buffer_width = aiseg.map_width;
      aiseg_info.buffer_height = aiseg.map_height;
      aiseg_info.buffer_size = aiseg.map_size;
      aiseg_info.semantic_class = aiseg.semantic_class_ver;
      aiseg_info.person_class = aiseg.person_class_ver;

      aiseg_info.coordinate_x = aiseg.ai3ao_crop.x;
      aiseg_info.coordinate_y = aiseg.ai3ao_crop.y;
      aiseg_info.coordinate_width = aiseg.ai3ao_crop.width;
      aiseg_info.coordinate_height = aiseg.ai3ao_crop.height;

      aiseg_info.semantic_addr =
          reinterpret_cast<const void*>(map_ptr->semantic_map);
      aiseg_info.person_addr =
          reinterpret_cast<const void*>(map_ptr->person_map);
      MY_LOGD_IF(log_prop, "[%s:%d] af_aiseg =%d, [%d %d %d %d]\n",
                 __FUNCTION__, __LINE__, aiseg.is_enabled,
                 aiseg.semantic_class_ver, aiseg.person_class_ver,
                 aiseg.map_width, aiseg.map_height);
    }
  } else {
    aiseg_info.enable_status = 0;
    aiseg_info.request_id = 0;
    aiseg_info.buffer_width = 0;
    aiseg_info.buffer_height = 0;
    aiseg_info.buffer_size = 0;
    aiseg_info.semantic_class = 0;
    aiseg_info.person_class = 0;

    aiseg_info.coordinate_x = 0;
    aiseg_info.coordinate_y = 0;
    aiseg_info.coordinate_width = 0;
    aiseg_info.coordinate_height = 0;

    aiseg_info.semantic_addr = nullptr;
    aiseg_info.person_addr = nullptr;
  }

  auto prop = NSCam::Utils::Properties::property_get_int32(
      "vendor.mgr3a.config.afasst", 1);
  if (prop == 1) {
    // struct afasst_cfg_ext test_data;
    af_assist_Unit units[] = {
        {0, &(info_out->afasst_calc), sizeof(info_out->afasst_calc)},
        // {1, &(test_data), sizeof(struct afasst_cfg_ext)},
    };
    af_assist_Group group = {sizeof(units) / sizeof(*units), &units[0]};
    IAfAssistMgr::GetInstance(idx).Process(AFASSIST_CALCULATE, &group,
                                           sizeof(group));
  }

  return 0;
}

int32_t AfAssistMgrAdapt::GetInfo(const Mgr3AParam& mgr_param,
                                  const mtk_result_event& mgr_event,
                                  af_assist_output_ctrl* const out) {
  auto& idx = mgr_param.comm->sensor_idx;
  auto& dev = mgr_param.comm->sensor_static_info_array.at(idx).dev_id;
  auto& req_id = mgr_param.request_id;

  if (mgr_event.is_first_n_frame_enq) {
    uint64_t req_id = mgr_event.first_n_frame_enq_id;
    af_assist_output_ctrl::Key key_t = {};
    af_assist_output_ctrl::Value val_t = {};
    out->ReadFromTemp(key_t, val_t);

    auto uniq_ptr = std::make_unique<std::vector<uint8_t>>(*val_t.sp_vec);
    af_assist_output_ctrl::Key key = { .enq_id = std::nullopt,
                                 .uniq_id = req_id, .is_final = true };
    out->Write(key, std::move(uniq_ptr));

    return 0;
  }

    auto uniq_ptr = std::make_unique<std::vector<uint8_t>>();
    // IAfAssistMgr::GetInstance(idx).GetResult(req_id, uniq_ptr.get());
    // out->Write(req_id, std::move(uniq_ptr));
    PdStatMgr::GetInstance(idx)->GetResult(req_id, uniq_ptr.get());
    bool is_final = mgr_param.update_partial_result ? false : true;
    af_assist_output_ctrl::Key key = {
        .enq_id = std::nullopt, .uniq_id = req_id, .is_final = is_final};
    out->Write(key, std::move(uniq_ptr));

#if 0
    uint32_t size = 0;
    uint16_t* p_register = nullptr;
    int32_t ret =
        IAfAssistMgr::GetInstance(idx).SetSensrRegSetting(&size, &p_register);

    /*
    if (ret && size) {
      NSCam::IHalSensorList* const hal_sensor_list =
          NSCam::IHalSensorList::get();
      std::unique_ptr<NSCam::IHalSensor,
                      std::function<void(NSCam::IHalSensor*)>>
          hal_sensor(hal_sensor_list->createSensor(LOG_TAG, idx),
                     [](NSCam::IHalSensor* p) {
                       if (p)
                         p->destroyInstance(LOG_TAG);
                     });

      if (hal_sensor.get() != nullptr) {
        int32_t err = hal_sensor->sendCommand(
            dev, NSCam::SENSOR_CMD_SET_SENSOR_PDAF_REG_SETTING, (intptr_t)&size,
            (intptr_t)&p_register, 0);
      }
    }
    */
#endif

  return 0;
}

int32_t AfAssistMgrAdapt::Stop(
    const mtk_3a_stop& stop,
    const Mgr3AParam& mgr_param,
    mtk::hal3a::mgr3a::AfAssistInfo* const info_out) {
  auto& idx = mgr_param.comm->sensor_idx;

  auto prop = NSCam::Utils::Properties::property_get_int32(
      "vendor.mgr3a.config.afasst", 1);
  MY_LOGD("[%s:%d] idx(%d)", __FUNCTION__, __LINE__, idx);
  if (prop == 1) {
    uint32_t mutex_idx =
        (idx >= SENSOR_IDX_MAX_ADT) ? (SENSOR_IDX_MAX_ADT - 1) : idx;
    std::lock_guard<std::mutex> autoLock(g_lock[mutex_idx]);
    g_cfg_sta[mutex_idx] = 0;

    // struct afasst_cfg_ext test_data;
    af_assist_Unit units[] = {
        // {0, &(test_data), sizeof(struct afasst_cfg_ext)},
    };
    af_assist_Group group = {sizeof(units) / sizeof(*units), &units[0]};
    IAfAssistMgr::GetInstance(idx).Process(AFASSIST_STOP, &group,
                                           sizeof(group));
  }
  af_assist_output_ctrl& output_ctrl = mgr_param._3a_output->afasst;
  output_ctrl.clearQueue();

  return 0;
}

int32_t AfAssistMgrAdapt::Uninit(
    const mtk_3a_uninit& uninit,
    const Mgr3AParam& mgr_param,
    mtk::hal3a::mgr3a::AfAssistInfo* const info_out) {
  auto& idx = mgr_param.comm->sensor_idx;

  auto prop = NSCam::Utils::Properties::property_get_int32(
      "vendor.mgr3a.config.afasst", 1);
  MY_LOGD("[%s:%d] idx(%d)", __FUNCTION__, __LINE__, idx);
  if (prop == 1) {
    // struct afasst_cfg_ext test_data;
    af_assist_Unit units[] = {
        // {0, &(test_data), sizeof(struct afasst_cfg_ext)},
    };
    af_assist_Group group = {sizeof(units) / sizeof(*units), &units[0]};
    IAfAssistMgr::GetInstance(idx).Process(AFASSIST_UNINIT, &group,
                                           sizeof(group));
  }

  return 0;
}

int32_t AfAssistMgrAdapt::Pause(
    const Mgr3AParam& mgr_param,
    mtk::hal3a::mgr3a::AfAssistInfo* const /*info_out*/) {
  auto& idx = mgr_param.comm->sensor_idx;

  uint32_t mutex_idx =
      (idx >= SENSOR_IDX_MAX_ADT) ? (SENSOR_IDX_MAX_ADT - 1) : idx;
  std::lock_guard<std::mutex> autoLock(g_lock[mutex_idx]);

  MY_LOGD("[%s:%d] idx(%d) cfg_sta(%d)", __FUNCTION__, __LINE__, idx,
          g_cfg_sta[mutex_idx]);
  g_cfg_sta[mutex_idx] = 0;

  // struct afasst_cfg_ext test_data;
  af_assist_Unit units[] = {
      // {0, &(test_data), sizeof(struct afasst_cfg_ext)},
  };
  af_assist_Group group = {sizeof(units) / sizeof(*units), &units[0]};
  IAfAssistMgr::GetInstance(idx).Process(AFASSIST_STOP, &group, sizeof(group));
  return 0;
}

int32_t AfAssistMgrAdapt::Resume(
    const Mgr3AParam& mgr_param,
    mtk::hal3a::mgr3a::AfAssistInfo* const info_out) {
  auto& idx = mgr_param.comm->sensor_idx;

  uint32_t mutex_idx =
      (idx >= SENSOR_IDX_MAX_ADT) ? (SENSOR_IDX_MAX_ADT - 1) : idx;
  std::lock_guard<std::mutex> autoLock(g_lock[mutex_idx]);

  MY_LOGD("[%s:%d] idx(%d) cfg_sta(%d)", __FUNCTION__, __LINE__, idx,
          g_cfg_sta[mutex_idx]);
  if (g_cfg_sta[mutex_idx] == 0) {
    // struct afasst_cfg_ext test_data;
    af_assist_Unit units[] = {
        {0, &(info_out->afasst_config), sizeof(info_out->afasst_config)},
        // {1, &(test_data), sizeof(struct afasst_cfg_ext)},
    };
    af_assist_Group group = {sizeof(units) / sizeof(*units), &units[0]};
    IAfAssistMgr::GetInstance(idx).Process(AFASSIST_CONFIG, &group,
                                           sizeof(group));
    g_cfg_sta[mutex_idx] = 1;
  }
  return 0;
}
