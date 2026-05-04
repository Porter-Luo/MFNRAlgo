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
#define LOG_TAG "FLW"

#include <af_assist_buf_mgr.h>       // class AfAsstBufMgr,
#include <af_assist_custom_param.h>  // SPDProfile_t
#include <af_assist_utils.h>
#include <algo_flow/af_assist_flow.h>

#include <math.h>
#include <time.h>
#include <array>
#include <cinttypes>
#include <map>
#include <memory>
#include <string>
#include <utility>

// Customized DB
#include "BasicModule/db_Type.h"
#include "SQLiteModule/sqlitemod_Function.h"

enum { IMAGE_NORMAL = 0, IMAGE_H_MIRROR, IMAGE_V_MIRROR, IMAGE_HV_MIRROR };

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
template <typename T>
struct INST_T {
  std::once_flag onceFlag;
  std::unique_ptr<T> instance;
};

#define AF_ASST_SENSOR_IDX_MAX 8
#define MY_INST_AFASST INST_T<AfAssistFlow>
static std::array<MY_INST_AFASST, AF_ASST_SENSOR_IDX_MAX> g_Multiton;

AfAssistFlow* AfAssistFlow::GetInstance(int32_t sensor_index) {
  if (sensor_index >= AF_ASST_SENSOR_IDX_MAX || sensor_index < 0) {
    return NULL;
  }

  MY_INST_AFASST& rSingleton = g_Multiton[sensor_index];
  std::call_once(rSingleton.onceFlag, [&] {
    rSingleton.instance = std::make_unique<AfAssistFlow>(sensor_index);
  });

  return rSingleton.instance.get();
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
AfAssistFlow::AfAssistFlow(int32_t sensor_dev) {
  m_sensor_dev = sensor_dev;
  m_pAFAssistAlgo = nullptr;
  memset(&m_pd_res_pkg, 0,
         sizeof(struct pd_result_package) * AF_ASSIST_TYPE_NUM);
  memset(&m_sPDBlockInfoCali, 0, sizeof(PD_CONFIG_T));
  memset(&m_algoCapacity, 0, sizeof(AF_ASSIST_CAPACITY_T));
  m_pAfAsstBufMgr = nullptr;
  memset(&m_flow_tuning_param[0], 0, sizeof(int32_t) * AF_ASSIST_TUNING_SIZE);
  memset(&m_pw_hw_info, 0, sizeof(struct pd_hw_info));
  m_run_pd_count = 0;
  m_run_pd_by_subsampling = 0;
  m_run_ai_by_preview_cam = 1;
  m_debug_enable = 0;
  m_debug_pd_dump = 0;
  m_cat_enable = 0;
  m_auto_test_error = 0;
  m_sensor_id = 0;
  {
    m_pd_buf_xsz = 0;
    m_pd_buf_ysz = 0;
    m_pd_buf_sz = 0;
    for (uint32_t i = 0; i < 4; i++) {
      m_pd_buf_vc[i] = 0;
      m_pd_buf_ptr[i] = nullptr;
    }
  }
  memset(&m_util_list, 0, sizeof(struct UtilFuncPtr));
  memset(m_log_str, 0, sizeof(char) * 2048);
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
AfAssistFlow::~AfAssistFlow() {}

int32_t AfAssistFlow::Config(const struct af_assist_flow_config& config_data,
                             const struct pd_hw_info& pd_distribution_info,
                             const UtilFuncPtr& func_ptr) {
  int32_t ret = 0;
  const struct pd_profile_data& pd_profile = config_data.pd_profile;
  m_util_list = func_ptr;

  AFASST_LOGD("[%s] dev(%d) +", __FUNCTION__, m_sensor_dev);

  m_debug_enable = config_data.debug_enable;
  m_debug_pd_dump = config_data.debug_pd_dump;
  m_cat_enable = config_data.auto_test_enable;
  m_auto_test_error = 0;
  m_sensor_id = pd_profile.sensor_id;
  m_run_pd_count = 0;
  memset(&m_flow_tuning_param[0], 0, sizeof(int32_t) * AF_ASSIST_TUNING_SIZE);
  memcpy(&m_pw_hw_info, &pd_distribution_info, sizeof(struct pd_hw_info));
  {
    m_pd_buf_xsz = 0;
    m_pd_buf_ysz = 0;
    m_pd_buf_sz = 0;
    for (uint32_t i = 0; i < 4; i++) {
      m_pd_buf_vc[i] = 0;
      m_pd_buf_ptr[i] = nullptr;
    }
  }

  NSCamAfAsst::SPDProfile_t s_pd_profile;
  memset(&s_pd_profile, 0, sizeof(NSCamAfAsst::SPDProfile_t));
  s_pd_profile.BufType = pd_profile.buffer_type;
  s_pd_profile.uImgXsz = pd_profile.image_x_size;
  s_pd_profile.uImgYsz = pd_profile.image_y_size;
  s_pd_profile.uFullXsz = pd_profile.full_raw_x_size;
  s_pd_profile.uFullYsz = pd_profile.full_raw_y_size;
  s_pd_profile.i4SensorMode = pd_profile.sensor_mode;
  s_pd_profile.i4CurrSensorId = pd_profile.sensor_id;
  s_pd_profile.bSensorModeSupportPD = pd_profile.sensor_mode_support_pd;

  NSCamAfAsst::get_AfAssist_tuning(pd_profile.sensor_id,
                                   &m_flow_tuning_param[0]);

  if (m_flow_tuning_param[0] > 0) {
    m_run_ai_by_preview_cam = 0;
  }
  if (m_flow_tuning_param[3] > 0) {
    m_run_pd_by_subsampling = m_flow_tuning_param[3];
  }

  if (m_pAfAsstBufMgr == nullptr) {
    m_pAfAsstBufMgr = NSCamAfAsst::AfAsstBufMgr::createInstance(s_pd_profile);
  }

  if (m_pAFAssistAlgo == nullptr) {
    m_pAFAssistAlgo = NS3A::IAfAssist::createInstance(m_sensor_dev, 0);
  }

  if (m_pAFAssistAlgo) {
    PD_INIT_T initPdData;

    // get calibration data
    uint32_t pd_cal_data_size = config_data.calib_data.pd_calib_data_size;
    if (pd_cal_data_size > PD_CALI_DATA_SIZE) {
      AFASST_LOGE("[%s] dev(%d) algo cal size (%d/%d) is wrong", __FUNCTION__,
                  m_sensor_dev, pd_cal_data_size, PD_CALI_DATA_SIZE);
      pd_cal_data_size = PD_CALI_DATA_SIZE;
    }
    if (pd_cal_data_size > 0) {
      initPdData.rPDNVRAM.rCaliData.i4Size = pd_cal_data_size;
      memcpy(initPdData.rPDNVRAM.rCaliData.uData,
             config_data.calib_data.pd_calib_data, pd_cal_data_size);
      initPdData.rPDNVRAM.rCaliData.i4CalibMode = ePD_CALIB_PD01;

      if (m_pAfAsstBufMgr) {
        int32_t pd_calib_mode = 0;
        if (m_pAfAsstBufMgr->SendCommand(
                NSCamAfAsst::kBufMgrCmd_GetPDCalibMode,
                reinterpret_cast<void*>(&pd_calib_mode))) {
          initPdData.rPDNVRAM.rCaliData.i4CalibMode = pd_calib_mode;
        }
      } else {
        if (pd_distribution_info.pd_block_info.mode_index > 0) {
          initPdData.rPDNVRAM.rCaliData.i4CalibMode =
              pd_distribution_info.pd_block_info.mode_index;
        }
      }
    }

    int32_t algo_ret = E_3A_ERR;
    NS3A::IAfAssist::ParamUnit units[] = {
        {0, &(initPdData), sizeof(initPdData)},
        {1, &(m_sPDBlockInfoCali), sizeof(m_sPDBlockInfoCali)},
        {2, &(algo_ret), sizeof(int)},
    };
    NS3A::IAfAssist::ParamGroup group = {sizeof(units) / sizeof(*units),
                                         &units[0]};
    m_pAFAssistAlgo->Process(NS3A::IAfAssist::AF_ASSIST_INIT, &group,
                             sizeof(group));

    ret = (algo_ret == S_3A_OK) ? MTRUE : MFALSE;

    if (ret) {
      AFASST_LOGD(
          "[%s] InitPD pass. Sensor type:%d. Calibration data info: cali raw "
          "size(%d, %d). PD block info: offset(%d, %d), pitch size(%d, %d), "
          "sub block size(%d, %d), block number(%d, %d), pair number(%d) "
          "calib mode(%d)",
          __FUNCTION__, m_sPDBlockInfoCali.i4SensorType,
          m_sPDBlockInfoCali.i4RawWidth, m_sPDBlockInfoCali.i4RawHeight,
          m_sPDBlockInfoCali.sPdBlockInfo.i4OffsetX,
          m_sPDBlockInfoCali.sPdBlockInfo.i4OffsetY,
          m_sPDBlockInfoCali.sPdBlockInfo.i4PitchX,
          m_sPDBlockInfoCali.sPdBlockInfo.i4PitchY,
          m_sPDBlockInfoCali.sPdBlockInfo.i4SubBlkW,
          m_sPDBlockInfoCali.sPdBlockInfo.i4SubBlkH,
          m_sPDBlockInfoCali.sPdBlockInfo.i4BlockNumX,
          m_sPDBlockInfoCali.sPdBlockInfo.i4BlockNumY,
          m_sPDBlockInfoCali.sPdBlockInfo.i4PairNum,
          initPdData.rPDNVRAM.rCaliData.i4CalibMode);
      ret = SetPDInfo(pd_distribution_info);

      // uint32_t x_sz = m_PDBlockInfo.i4BlockNumX * m_PDBlockInfo.i4PitchX /
      // m_PDBlockInfo.i4SubBlkW; uint32_t y_sz = m_PDBlockInfo.i4BlockNumY *
      // m_PDBlockInfo.i4PitchY / m_PDBlockInfo.i4SubBlkH * 2;
      const struct pd_block_info& blk_info = pd_distribution_info.pd_block_info;
      if (m_pw_hw_info.pd_support_type == 1) {
        uint32_t pd_pattern =
            pd_distribution_info.pd_block_info.map_info[0].pd_pattern;
        // unit : pixel
        if (pd_pattern == 2) {
          m_pd_buf_xsz = m_pw_hw_info.pd_raw_x_size / 4;  // L & R per two bytes
          m_pd_buf_ysz = m_pw_hw_info.pd_raw_y_size * 2;
        } else if (pd_pattern == 3) {
          m_pd_buf_xsz =
              m_pw_hw_info.pd_raw_x_size / 2;  // L or R per two bytes
          m_pd_buf_ysz = m_pw_hw_info.pd_raw_y_size;
        }
        m_pd_buf_sz = m_pd_buf_xsz * m_pd_buf_ysz;

        if (m_pd_buf_sz > 0) {
          m_pd_buf_vc[0] = 0;
          m_pd_buf_ptr[0] = new uint16_t[m_pd_buf_sz];
          memset(m_pd_buf_ptr[0], 0, sizeof(uint16_t) * m_pd_buf_sz);
        }
      } else {
        m_pd_buf_xsz =
            blk_info.blk_num_x * blk_info.pitch_x / blk_info.sub_blk_w;
        m_pd_buf_ysz =
            blk_info.blk_num_y * blk_info.pitch_y / blk_info.sub_blk_h * 2;

        m_pd_buf_sz = m_pd_buf_xsz * m_pd_buf_ysz;

        for (uint32_t i = 0; i < pd_distribution_info.pd_vc_info_num; i++) {
          auto& vc_buf_info = pd_distribution_info.vc_buf_info[i];

          uint32_t is_matched = 0;
          for (uint32_t j = 0; j < 4; j++) {
            auto& map_info = pd_distribution_info.pd_block_info.map_info[j];
            if ((vc_buf_info.feature == map_info.vc_feature) ||
                ((map_info.vc_feature == 0) && (map_info.pd_pattern > 0))) {
              is_matched = 1;
              break;
            }
          }
          if (is_matched) {
            // Must be RAW10
            uint32_t vc_buf_size = vc_buf_info.width * vc_buf_info.height;
            if (vc_buf_size != m_pd_buf_sz) {
              AFASST_LOGW(
                  "[%s] VC buffer size(%d) & PD allocated buffer size(%d) are "
                  "mismatched.",
                  __FUNCTION__, vc_buf_size, m_pd_buf_sz);
            }
            if (vc_buf_size > m_pd_buf_sz) {
              m_pd_buf_sz = vc_buf_size;
            }
            m_pd_buf_vc[i] = vc_buf_info.feature;
            m_pd_buf_ptr[i] = new uint16_t[m_pd_buf_sz];
            memset(m_pd_buf_ptr[i], 0, sizeof(uint16_t) * m_pd_buf_sz);
          }
        }
      }

      // Auto Test Flow
      if (m_cat_enable) {
        const struct pd_block_info& blk_info =
            pd_distribution_info.pd_block_info;
        const PD_BLOCK_INFO_T& blk_info_cal = m_sPDBlockInfoCali.sPdBlockInfo;
        AFASST_LOGW(
            "[CAT][AF] pd_blk_src:0 offset_x:%d offset_y:%d pitch_x:%d "
            "pitch_y:%d density_x:%d density_y:%d pair_num:%d "
            "blk_num_x:%d blk_num_y:%d mirror_flip:%d",
            blk_info.offset_x, blk_info.offset_y, blk_info.pitch_x,
            blk_info.pitch_y, blk_info.sub_blk_w, blk_info.sub_blk_h,
            blk_info.pair_num, blk_info.blk_num_x, blk_info.blk_num_y,
            blk_info.mirror_flip);
        AFASST_LOGW(
            "[CAT][AF] pd_blk_src:1 offset_x:%d offset_y:%d pitch_x:%d "
            "pitch_y:%d density_x:%d density_y:%d pair_num:%d "
            "blk_num_x:%d blk_num_y:%d",
            blk_info_cal.i4OffsetX, blk_info_cal.i4OffsetY,
            blk_info_cal.i4PitchX, blk_info_cal.i4PitchY,
            blk_info_cal.i4SubBlkW, blk_info_cal.i4SubBlkH,
            blk_info_cal.i4PairNum, blk_info_cal.i4BlockNumX,
            blk_info_cal.i4BlockNumY);
      }
    } else {
      AFASST_LOGE("[%s] InitPD fail. calib mode(%d)", __FUNCTION__,
                  initPdData.rPDNVRAM.rCaliData.i4CalibMode);
    }
  } else {
    AFASST_LOGW("[%s] not support algo(%p) bufmgr(%p)", __FUNCTION__,
                m_pAFAssistAlgo, m_pAfAsstBufMgr);
    ret = MFALSE;
    m_pAFAssistAlgo = nullptr;
  }

  AFASST_LOGD("[%s] dev(%d) algo(%p) bufmgr(%p) param[%d, %d] ret(%d) -",
              __FUNCTION__, m_sensor_dev, m_pAFAssistAlgo, m_pAfAsstBufMgr,
              m_run_ai_by_preview_cam, m_run_pd_by_subsampling, ret);

  return ret;
}

int32_t AfAssistFlow::SetPDInfo(const struct pd_hw_info& pd_distribution_info) {
  /* const struct pd_block_info& PDBlockInfo =
     pd_distribution_info.pd_block_info; */
  const struct sensor_crop_windows_info& SensorCropInfo =
      pd_distribution_info.sensor_crop_info;
  int32_t sensor_mode = pd_distribution_info.sensor_mode;
  int32_t image_x_size = pd_distribution_info.image_x_size;
  int32_t image_y_size = pd_distribution_info.image_y_size;

  struct pd_block_info PDBlockInfo;
  memcpy(&PDBlockInfo, &pd_distribution_info.pd_block_info,
         sizeof(struct pd_block_info));

  int32_t ret = 0;

  /*
   * Raw buffer information, bit depth, can be got when buffer is dequed.
   * So configuring pd algorithm can be finished when first time pd buffer is
   * dequeued
   */
  int32_t cfg_state = S_3A_OK;

  // orientation information.
  ePDWIN_ORIENTATION_T PDOrientation;
  switch (PDBlockInfo.mirror_flip) {
    /* 0:IMAGE_NORMAL,1:IMAGE_H_MIRROR,2:IMAGE_V_MIRROR,3:IMAGE_HV_MIRROR*/
    case IMAGE_HV_MIRROR:
      PDOrientation = ePDWIN_M1F1;
      break;
    case IMAGE_V_MIRROR:
      PDOrientation = ePDWIN_M0F1;
      break;
    case IMAGE_H_MIRROR:
      PDOrientation = ePDWIN_M1F0;
      break;
    case IMAGE_NORMAL:
    default:
      PDOrientation = ePDWIN_M0F0;
      break;
  }
  AFASST_LOGD(
      "[set_blk_info] mirror flip info : kernel(%d):{[0]IMAGE_NORMAL "
      "[1]IMAGE_H_MIRROR [2]IMAGE_V_MIRROR [3]IMAGE_HV_MIRROR} set to "
      "algo(%d):{[0]ePDWIN_M0F0 [1]ePDWIN_M0F1 [2]ePDWIN_M1F0 [3]ePDWIN_M1F1}",
      PDBlockInfo.mirror_flip, PDOrientation);

  //
  // int32_t pd_orientation_result =
  //    (m_pAFAssistAlgo) ? m_pAFAssistAlgo->setPDOrientation(PDOrientation)
  //                      : E_3A_ERR;
  int32_t pd_orientation_result = E_3A_ERR;
  if (m_pAFAssistAlgo) {
    NS3A::IAfAssist::ParamUnit units[] = {
        {0, &(PDOrientation), sizeof(PDOrientation)},
        {1, &(pd_orientation_result), sizeof(int32_t)},
    };
    NS3A::IAfAssist::ParamGroup group = {sizeof(units) / sizeof(*units),
                                         &units[0]};
    m_pAFAssistAlgo->Process(NS3A::IAfAssist::SET_PD_ORIENTATION, &group,
                             sizeof(group));
  }
  if (pd_orientation_result == S_3A_OK) {
    // pd data information.
    PD_CONFIG_T algCfg;
    memset(&algCfg, 0, sizeof(PD_CONFIG_T));

    algCfg.i4RawWidth = image_x_size;
    algCfg.i4RawHeight = image_y_size;

    uint32_t crop_idx = sensor_mode;
    if (crop_idx >= MAX_PD_CROP_MODE_NUM) {
      AFASST_LOGE(
          "[set_blk_info] Please check crop mode number in kernel driver: "
          "crop_mode_number(%d/%d)",
          crop_idx, sensor_mode);
      crop_idx = 0;
    }

    int32_t full_raw_calc = 0;
    int32_t is_scaled_full_raw_mode = 0;
    struct NSCamAfAsst::scale_full_raw_size scale_raw_size;
    memset(&scale_raw_size, 0, sizeof(scale_raw_size));

    if (m_pAfAsstBufMgr) {
      is_scaled_full_raw_mode = m_pAfAsstBufMgr->SendCommand(
          NSCamAfAsst::kBufMgrCmd_GetScaleFullRawSize,
          reinterpret_cast<void*>(&scale_raw_size));
    }

    algCfg.i4FullRawWidth = m_sPDBlockInfoCali.i4RawWidth;
    algCfg.i4FullRawHeight = m_sPDBlockInfoCali.i4RawHeight;
    // the FullRawOffset is described as the coordinator of first (0,0)
    // pixle of current sensor mode relative to the sensor mode druing
    // calibration.
    algCfg.i4FullRawXOffset = PDBlockInfo.crop[crop_idx][0];
    algCfg.i4FullRawYOffset = PDBlockInfo.crop[crop_idx][1];
    full_raw_calc = 1;

    if (is_scaled_full_raw_mode && scale_raw_size.full_raw_width > 0 &&
        scale_raw_size.full_raw_height > 0) {
      algCfg.i4FullRawWidth = scale_raw_size.full_raw_width;
      algCfg.i4FullRawHeight = scale_raw_size.full_raw_height;
      full_raw_calc = 2;
    } else {
/* the upper crop region size isn't equal to the the lower crop region's */
#define CROP_TOLERANCE 10
      int32_t calc_full_raw_w =
          algCfg.i4FullRawXOffset * 2 + algCfg.i4RawWidth - CROP_TOLERANCE;
      int32_t calc_full_raw_h =
          algCfg.i4FullRawYOffset * 2 + algCfg.i4RawHeight - CROP_TOLERANCE;

      if ((PDBlockInfo.full_raw_w > calc_full_raw_w) &&
          (PDBlockInfo.full_raw_h > calc_full_raw_h)) {
        algCfg.i4FullRawWidth = PDBlockInfo.full_raw_w;
        algCfg.i4FullRawHeight = PDBlockInfo.full_raw_h;
        full_raw_calc = 3;
      }
    }

    // Auto Test Flow
    int32_t crop_sz_chk_fail = 0;
    int32_t blk_num_chk_fail = 0;
    int32_t width_diff = algCfg.i4FullRawWidth - algCfg.i4RawWidth;
    int32_t height_diff = algCfg.i4FullRawHeight - algCfg.i4RawHeight;
    int32_t pd_raw_width =
        algCfg.sPdBlockInfo.i4BlockNumX * algCfg.sPdBlockInfo.i4PitchX;
    int32_t pd_raw_height =
        algCfg.sPdBlockInfo.i4BlockNumY * algCfg.sPdBlockInfo.i4PitchY;
    if ((width_diff < 0) || (height_diff < 0)) {
      crop_sz_chk_fail = 1;
    } else {
      if ((width_diff != PDBlockInfo.crop[crop_idx][0] * 2) ||
          (height_diff != PDBlockInfo.crop[crop_idx][1] * 2)) {
        crop_sz_chk_fail = 1;
      }
    }
    if ((pd_raw_width > algCfg.i4RawWidth) ||
        (pd_raw_height > algCfg.i4RawHeight)) {
      blk_num_chk_fail = 1;
    }
    if (crop_sz_chk_fail) {
      m_auto_test_error = 2;
    }
    if (blk_num_chk_fail) {
      m_auto_test_error = 3;
    }

    if (m_cat_enable) {
      AFASST_LOGW(
          "[CAT][AF] full_raw_width:%d full_raw_height:%d raw_width:%d "
          "raw_height:%d "
          "crop_x:%d crop_y:%d full_raw_offset_x:%d full_raw_offset_x:%d ",
          algCfg.i4FullRawWidth, algCfg.i4FullRawHeight, algCfg.i4RawWidth,
          algCfg.i4RawHeight, PDBlockInfo.crop[crop_idx][0],
          PDBlockInfo.crop[crop_idx][1], algCfg.i4FullRawXOffset,
          algCfg.i4FullRawYOffset);
    }

    if (/* */
        (algCfg.i4FullRawXOffset != PDBlockInfo.crop[crop_idx][0]) ||
        (algCfg.i4FullRawYOffset != PDBlockInfo.crop[crop_idx][1]) ||
        (crop_sz_chk_fail == 1)) {
      AFASST_LOGE(
          "[set_blk_info] Calculing FullRawOffset is fail:(%d,%d)!=(%d,%d). "
          "crop information(%d/%d/%d/%d/%d/%d/%d/%d/%d/%d/%d/%d/%d/%d/%d/%d)",
          algCfg.i4FullRawXOffset, algCfg.i4FullRawYOffset,
          PDBlockInfo.crop[crop_idx][0], PDBlockInfo.crop[crop_idx][1],
          SensorCropInfo.full_w, SensorCropInfo.full_h,
          SensorCropInfo.x0_offset, SensorCropInfo.y0_offset,
          SensorCropInfo.w0_size, SensorCropInfo.h0_size,
          SensorCropInfo.scale_w, SensorCropInfo.scale_h,
          SensorCropInfo.x1_offset, SensorCropInfo.y1_offset,
          SensorCropInfo.w1_size, SensorCropInfo.h1_size,
          SensorCropInfo.x2_tg_offset, SensorCropInfo.y2_tg_offset,
          SensorCropInfo.w2_tg_size, SensorCropInfo.h2_tg_size);
      // Auto Test Flow
      if (m_cat_enable) {
        AFASST_LOGW(
            "[CAT][AF] sensor_support_pd:1 flow_support_pd:1 pd_error:%d "
            "pd_freq:100",
            m_auto_test_error);
      }
    }

#define USE_DRV_PD_COORDINATOR 1  // [TODO] set as 0
#if USE_DRV_PD_COORDINATOR
    algCfg.i4DRVBlockInfoUseEn = 1;
#else
    algCfg.i4DRVBlockInfoUseEn = 0;
#endif

    /* Condition checking */
    if (PDBlockInfo.blk_num_x == 0 && PDBlockInfo.blk_num_y == 0) {
      AFASST_LOGE(
          "[set_blk_info] Please check block number setting in kernel driver: "
          "blk_num_x(%d) blk_num_y(%d)",
          PDBlockInfo.blk_num_x, PDBlockInfo.blk_num_y);
      cfg_state = E_3A_ERR;
    }

    if (PDBlockInfo.pair_num > MAX_PD_POS_PAIR_NUM) {
      AFASST_LOGE(
          "[set_blk_info] Please check pair number setting in kernel driver: "
          "pair_num(%d)",
          PDBlockInfo.pair_num);
      PDBlockInfo.pair_num = MAX_PD_POS_PAIR_NUM;
    }

    algCfg.sPdBlockInfo.i4BlockNumX = PDBlockInfo.blk_num_x;
    algCfg.sPdBlockInfo.i4BlockNumY = PDBlockInfo.blk_num_y;
    algCfg.sPdBlockInfo.i4PairNum = PDBlockInfo.pair_num;
    algCfg.sPdBlockInfo.i4PitchX = PDBlockInfo.pitch_x;
    algCfg.sPdBlockInfo.i4PitchY = PDBlockInfo.pitch_y;
    algCfg.sPdBlockInfo.i4SubBlkH = PDBlockInfo.sub_blk_h;
    algCfg.sPdBlockInfo.i4SubBlkW = PDBlockInfo.sub_blk_w;

#if USE_DRV_PD_COORDINATOR
    /*******************************************************************************
     * Reference mirrorflip information to modify PD block information.
     * The i4OffsetX, i4OffsetY, i4PosL and i4PosR are calculated in full raw
     *domain without considering crop information.
     *******************************************************************************/
    uint32_t pitch_x = algCfg.sPdBlockInfo.i4PitchX;
    uint32_t pitch_y = algCfg.sPdBlockInfo.i4PitchY;
    uint32_t nblk_x = algCfg.sPdBlockInfo.i4BlockNumX;
    uint32_t nblk_y = algCfg.sPdBlockInfo.i4BlockNumY;
    uint32_t full_lOffx = PDBlockInfo.offset_x;
    uint32_t full_lOffy = PDBlockInfo.offset_y;

    // Current pd block offset related to full size coordinate
#if 0
    // Current image related full size coordinate
    uint32_t crop_x = algCfg.i4FullRawXOffset;
    uint32_t crop_y = algCfg.i4FullRawYOffset;

    int32_t shift_x = crop_x - full_lOffx;
    if (shift_x <= 0) {
      shift_x = -crop_x;
    } else if (shift_x % pitch_x) {
      shift_x = ((shift_x + (pitch_x - 1)) / pitch_x) * pitch_x - crop_x;
    } else {
      shift_x = (shift_x / pitch_x) * pitch_x - crop_x;
    }

    int32_t shift_y = crop_y - full_lOffy;
    if (shift_y <= 0) {
      shift_y = -crop_y;
    } else if (shift_y % pitch_y) {
      shift_y = ((shift_y + (pitch_y - 1)) / pitch_y) * pitch_y - crop_y;
    } else {
      shift_y = (shift_y / pitch_y) * pitch_y - crop_y;
    }
    AFASST_LOGD("coordinate shift in current sensor mode (%d, %d)", shift_x,
             shift_y);
#else
    // shift value is not considered for algorithm's input offset and
    // coordinator
    int32_t shift_x = 0;
    int32_t shift_y = 0;

    uint32_t crop_x = algCfg.i4FullRawXOffset;
    uint32_t crop_y = algCfg.i4FullRawYOffset;

    if (crop_x > 0 && crop_x > full_lOffx) {
      double crop_shift_block_x = (static_cast<double>(crop_x - full_lOffx) /
                                   static_cast<double>(pitch_x));
      int32_t shift_block_num = (PDBlockInfo.mirror_flip & 0x1)
                                    ? floor(crop_shift_block_x)
                                    : ceil(crop_shift_block_x);
      shift_x = shift_block_num * pitch_x;
      AFASST_LOGD(
          "[set_blk_info] crop_x(%d), full_lOffx(%d), crop_shift_block_x(%lf), "
          "shift_block_num(%d)",
          crop_x, full_lOffx, crop_shift_block_x, shift_block_num);
    }
    if (crop_y > 0 && crop_y > full_lOffy) {
      double crop_shift_block_y = (static_cast<double>(crop_y - full_lOffy) /
                                   static_cast<double>(pitch_y));
      int32_t shift_block_num = (PDBlockInfo.mirror_flip & 0x2)
                                    ? floor(crop_shift_block_y)
                                    : ceil(crop_shift_block_y);
      shift_y = shift_block_num * pitch_y;
      AFASST_LOGD(
          "[set_blk_info] crop_y(%d), full_lOffy(%d), crop_shift_block_y(%lf), "
          "shift_block_num(%d)",
          crop_y, full_lOffy, crop_shift_block_y, shift_block_num);
    }
    AFASST_LOGD(
        "[set_blk_info] coordinate shift in current sensor mode (%d, %d)",
        shift_x, shift_y);
#endif

    /*******************************************************************************
     * calculate pd pixels' position by orientation and crop information for
     *general separate function
     *******************************************************************************/
    uint32_t cur_lOffx = full_lOffx + shift_x;
    uint32_t cur_lOffy = full_lOffy + shift_y;
    uint32_t cur_rOffx = algCfg.i4FullRawWidth - cur_lOffx - pitch_x * nblk_x;
    uint32_t cur_rOffy = algCfg.i4FullRawHeight - cur_lOffy - pitch_y * nblk_y;
    uint32_t offx = (PDBlockInfo.mirror_flip & 0x1) ? cur_rOffx : cur_lOffx;
    uint32_t offy = (PDBlockInfo.mirror_flip & 0x2) ? cur_rOffy : cur_lOffy;
    //
    algCfg.sPdBlockInfo.i4OffsetX = offx;
    algCfg.sPdBlockInfo.i4OffsetY = offy;

    AFASST_LOGD(
        "[set_blk_info] mirror_flip(%x), block offset : left side(%d, %d) "
        "right side(%d, %d), offset set to algo(%d, %d)",
        PDBlockInfo.mirror_flip, cur_lOffx, cur_lOffy, cur_rOffx, cur_rOffy,
        algCfg.sPdBlockInfo.i4OffsetX, algCfg.sPdBlockInfo.i4OffsetY);

    //
    uint32_t pairNum = algCfg.sPdBlockInfo.i4PairNum;
    if (pairNum > MAX_PD_POS_PAIR_NUM) {
      AFASST_LOGE("[set_blk_info] max pd pair num (%d, %d, %d) is wrong",
                  pairNum, MAX_PD_PAIR_NUM, MAX_PD_POS_PAIR_NUM);
      pairNum = MAX_PD_POS_PAIR_NUM;
    }
    uint32_t pdPixels[MAX_PD_POS_PAIR_NUM * 2][2];
    for (uint32_t Pidx = 0; Pidx < pairNum; Pidx++) {
      uint32_t PosL_X = PDBlockInfo.pos_L[Pidx][0] + shift_x;
      uint32_t PosL_Y = PDBlockInfo.pos_L[Pidx][1] + shift_y;
      uint32_t PosR_X = PDBlockInfo.pos_R[Pidx][0] + shift_x;
      uint32_t PosR_Y = PDBlockInfo.pos_R[Pidx][1] + shift_y;

      if (PDBlockInfo.mirror_flip & 0x1) {  // mirror
        PosL_X = pitch_x - (PosL_X - cur_lOffx) - 1 + cur_rOffx;
        PosR_X = pitch_x - (PosR_X - cur_lOffx) - 1 + cur_rOffx;
      }
      if (PDBlockInfo.mirror_flip & 0x2) {  // flip
        PosL_Y = pitch_y - (PosL_Y - cur_lOffy) - 1 + cur_rOffy;
        PosR_Y = pitch_y - (PosR_Y - cur_lOffy) - 1 + cur_rOffy;
      }
      pdPixels[Pidx][0] = PosR_X;
      pdPixels[Pidx][1] = PosR_Y;
      pdPixels[Pidx + pairNum][0] = PosL_X;
      pdPixels[Pidx + pairNum][1] = PosL_Y;

      AFASST_LOGD(
          "[set_blk_info] pd coordinator [L](%3d, %3d)->(%3d, %3d), [R](%3d, "
          "%3d)->(%3d, %3d)",
          PDBlockInfo.pos_L[Pidx][0], PDBlockInfo.pos_L[Pidx][1], PosL_X,
          PosL_Y, PDBlockInfo.pos_R[Pidx][0], PDBlockInfo.pos_R[Pidx][1],
          PosR_X, PosR_Y);

      uint32_t idx =
          (PDBlockInfo.mirror_flip & 0x2) ? ((pairNum - 1) - Pidx) : Pidx;
      if (idx < MAX_PD_PAIR_NUM) {
        algCfg.sPdBlockInfo.i4PosR[idx][0] = pdPixels[Pidx][0];
        algCfg.sPdBlockInfo.i4PosR[idx][1] = pdPixels[Pidx][1];
        algCfg.sPdBlockInfo.i4PosL[idx][0] = pdPixels[Pidx + pairNum][0];
        algCfg.sPdBlockInfo.i4PosL[idx][1] = pdPixels[Pidx + pairNum][1];
      } else {
        AFASST_LOGE("[set_blk_info] the idx(%d) of Pos is wrong", idx);
      }
    }

#else
    uint32_t pairNum = algCfg.sPdBlockInfo.i4PairNum;
    for (uint32_t Pidx = 0; Pidx < pairNum; Pidx++) {
      algCfg.sPdBlockInfo.i4PosR[Pidx][0] = PDBlockInfo.pos_R[Pidx][0];
      algCfg.sPdBlockInfo.i4PosR[Pidx][1] = PDBlockInfo.pos_R[Pidx][1];
      algCfg.sPdBlockInfo.i4PosL[Pidx][0] = PDBlockInfo.pos_L[Pidx][0];
      algCfg.sPdBlockInfo.i4PosL[Pidx][1] = PDBlockInfo.pos_L[Pidx][1];

      AFASST_LOGD("[set_blk_info] pd coordinator [L](%3d, %3d), [R](%3d, %3d)",
                  PDBlockInfo.pos_L[Pidx][0], PDBlockInfo.pos_L[Pidx][1],
                  PDBlockInfo.pos_R[Pidx][0], PDBlockInfo.pos_R[Pidx][1]);
    }
#endif
    algCfg.i4Bits = 10;

    //
    int32_t pd_list_num = pd_distribution_info.pd_vc_info_num;
    QUAD_PD_FORMAT_T dens_pd_format[PD_VC_INFO_MAX_NUM];
    memset(dens_pd_format, 0, sizeof(QUAD_PD_FORMAT_T) * PD_VC_INFO_MAX_NUM);
    for (uint32_t i = 0; i < pd_list_num; i++) {
      dens_pd_format[i].i4BufStride = pd_distribution_info.vc_buf_info[i].width;
      dens_pd_format[i].i4BufWidth = pd_distribution_info.vc_buf_info[i].width;
      dens_pd_format[i].i4BufHeight =
          pd_distribution_info.vc_buf_info[i].height;
      dens_pd_format[i].i4Bits = 10;
      dens_pd_format[i].i4BinningX = 0;
      dens_pd_format[i].i4BinningY = 0;
      dens_pd_format[i].i4BufFmt = 0;
      dens_pd_format[i].i4ExpLvl = pd_distribution_info.vc_buf_info[i].exp_lv;
      dens_pd_format[i].i4DataType =
          pd_distribution_info.vc_buf_info[i].data_type;
      dens_pd_format[i].i4VCIdx = pd_distribution_info.vc_buf_info[i].feature;
      dens_pd_format[i].i4PDPEn = pd_distribution_info.vc_buf_info[i].pdp_en;
      if (pd_distribution_info.vc_buf_info[i].pdp_en) {
        dens_pd_format[i].sPdpParam.crp_pos_x =
            pd_distribution_info.vc_buf_info[i].pdp_parm.crp_pos_x;
        dens_pd_format[i].sPdpParam.crp_pos_y =
            pd_distribution_info.vc_buf_info[i].pdp_parm.crp_pos_y;
        dens_pd_format[i].sPdpParam.crp_sz_w =
            pd_distribution_info.vc_buf_info[i].pdp_parm.crp_sz_w;
        dens_pd_format[i].sPdpParam.crp_sz_h =
            pd_distribution_info.vc_buf_info[i].pdp_parm.crp_sz_h;
        dens_pd_format[i].sPdpParam.mbn_pow =
            pd_distribution_info.vc_buf_info[i].pdp_parm.mbn_pow;
        dens_pd_format[i].sPdpParam.mbn_dir =
            pd_distribution_info.vc_buf_info[i].pdp_parm.mbn_dir;
        dens_pd_format[i].sPdpParam.mbn_spar_hei =
            pd_distribution_info.vc_buf_info[i].pdp_parm.mbn_spar_hei;
        dens_pd_format[i].sPdpParam.mbn_spar_pow =
            pd_distribution_info.vc_buf_info[i].pdp_parm.mbn_spar_pow;
        dens_pd_format[i].sPdpParam.mbn_spar_fac =
            pd_distribution_info.vc_buf_info[i].pdp_parm.mbn_spar_fac;
        dens_pd_format[i].sPdpParam.mbn_spar_con1 =
            pd_distribution_info.vc_buf_info[i].pdp_parm.mbn_spar_con1;
        dens_pd_format[i].sPdpParam.mbn_spar_con0 =
            pd_distribution_info.vc_buf_info[i].pdp_parm.mbn_spar_con0;
      }
    }
    if (pd_list_num == 0) {
      /* RAW type */
      pd_list_num = 1;
      dens_pd_format[0].i4Bits = 10;
      dens_pd_format[0].i4VCIdx = 0;
      dens_pd_format[0].i4BufStride = m_pd_buf_xsz * 2;
      dens_pd_format[0].i4BufWidth = m_pd_buf_xsz * 2;
      dens_pd_format[0].i4BufHeight = m_pd_buf_ysz;
    }
    algCfg.i4QPdList = pd_list_num;
    QUAD_PD_FORMAT_T* p_dens_pd_format = &dens_pd_format[0];
    algCfg.ppQPdFormat = &p_dens_pd_format;

    for (uint32_t i = 0; i < algCfg.i4QPdList; i++) {
      QUAD_PD_FORMAT_T* tpQPdFormat = *algCfg.ppQPdFormat;
      AFASST_LOGD(
          "[set_blk_info] #%d, PD VC "
          "Info(VC_FEATURE=%d):DataType(0x%x)/ExpLvl(0x%x)/SIZEH(0x%x)/"
          "STRIDE(0x%x)/SIZEV(0x%x)/bufFmt[%d]/binning[%d,%d]",
          i, tpQPdFormat[i].i4VCIdx, tpQPdFormat[i].i4DataType,
          tpQPdFormat[i].i4ExpLvl, tpQPdFormat[i].i4BufWidth,
          tpQPdFormat[i].i4BufStride, tpQPdFormat[i].i4BufHeight,
          tpQPdFormat[i].i4BinningX, tpQPdFormat[i].i4BinningY,
          tpQPdFormat[i].i4BufFmt);
    }

    int32_t vc_pack_num = 0;
    if (m_pAfAsstBufMgr) {
      m_pAfAsstBufMgr->SendCommand(0x4003,
                                   reinterpret_cast<void*>(&vc_pack_num));
    } else {
      vc_pack_num = PDBlockInfo.vc_pack_num;
    }

    AFASST_LOGD(
        "[set_blk_info] configuration for algorithm : "
        "rawInfo(w[%d],h[%d],stride[%d],bits[%d],isPack[%d]) "
        "BlockInfo(blknum[%d,%d],offset[%d,%d],pairNum[%d],pitchSz[%d,%d],"
        "subblkSz[%d,%d]) fullRawOffset(%d,%d) fullRawSize(%d,%d) "
        "fullRawCalcType(%d) VCPackNum(%d)",
        algCfg.i4RawWidth, algCfg.i4RawHeight, algCfg.i4RawStride,
        algCfg.i4Bits, algCfg.i4IsPacked, algCfg.sPdBlockInfo.i4BlockNumX,
        algCfg.sPdBlockInfo.i4BlockNumY, algCfg.sPdBlockInfo.i4OffsetX,
        algCfg.sPdBlockInfo.i4OffsetY, algCfg.sPdBlockInfo.i4PairNum,
        algCfg.sPdBlockInfo.i4PitchX, algCfg.sPdBlockInfo.i4PitchY,
        algCfg.sPdBlockInfo.i4SubBlkH, algCfg.sPdBlockInfo.i4SubBlkW,
        algCfg.i4FullRawXOffset, algCfg.i4FullRawYOffset, algCfg.i4FullRawWidth,
        algCfg.i4FullRawHeight, full_raw_calc, vc_pack_num);

    // (4) check configure core PD algorithm is correct or not.
    int32_t algo_ret = E_3A_ERR;
    NS3A::IAfAssist::ParamUnit units[] = {
        {0, &(algCfg), sizeof(algCfg)},
        {1, &(m_algoCapacity), sizeof(m_algoCapacity)},
        {2, &(algo_ret), sizeof(int)},
        {3, &(vc_pack_num), sizeof(int)},
    };
    NS3A::IAfAssist::ParamGroup group = {sizeof(units) / sizeof(*units),
                                         &units[0]};
    m_pAFAssistAlgo->Process(NS3A::IAfAssist::SET_PD_BLOCK_INFO, &group,
                             sizeof(group));
    if (algo_ret != S_3A_OK) {
      cfg_state = E_3A_ERR;
      AFASST_LOGW(
          "[set_blk_info] set pd block info to PD algorithm fail. Please check "
          "pd blcok information setting in sener driver.");
    }
  } else {
    cfg_state = E_3A_ERR;
    AFASST_LOGW(
        "[set_blk_info] set orientation information to algorithm fail. Please "
        "find pd algorithm owner.");
  }

  //
  if (cfg_state == S_3A_OK) {
    AFASST_LOGD(
        "[set_blk_info] Configuring PD algorithm pass (capacity-cv_cpu:%d, "
        "cv_vpu:%d, ai_mdla:%d, ai_tflite:%d). Ready for calculation.",
        m_algoCapacity.CV_CPU, m_algoCapacity.CV_VPU, m_algoCapacity.AI_MDLA,
        m_algoCapacity.AI_TFLITE);
    ret = 1;
  } else {
    AFASST_LOGD(
        "[set_blk_info] Configuring PD algorithm fail. Please check pd blcok "
        "information setting in sener driver.");
    ret = 0;
  }

  return ret;
}

int32_t AfAssistFlow::UpdateTuningInfo(
    const struct afassist_tuning_info& tuning_info,
    char* tuning_db_path) {
  int32_t ret = 0;

  if (m_pAFAssistAlgo == nullptr) {
    m_pAFAssistAlgo = NS3A::IAfAssist::createInstance(m_sensor_dev, 0);
  }

  pd_ParamMapKey paramMapKey = {0};

  paramMapKey.db_CustomIDPD = tuning_info.db_key_custom_00;
  paramMapKey.db_ProjectIDPD = tuning_info.db_key_project;
  paramMapKey.db_SensorIDPD = tuning_info.db_key_sensor_id;
  paramMapKey.db_ActionIDPD = tuning_info.db_key_action;
  paramMapKey.db_SensorModeIDPD = tuning_info.db_key_sensor_mode;
  paramMapKey.db_AppIDPD = tuning_info.db_key_app;
  paramMapKey.db_CameraModuleIDPD = tuning_info.db_camera_module;
  paramMapKey.db_CustomFeatureIDPD = tuning_info.db_custom_feature;

  int32_t pd_subsampling_param = -1;

  const char* map_db_path = sqlitemod::getDBPathFromInstall(tuning_db_path);
  const char* param_db_path =
      sqlitemod::getDBPathFromInstall<db_kIdx_pd>(tuning_db_path);

  NS3A::IAfAssist::ParamUnit units[] = {
      {0, &(paramMapKey), sizeof(pd_ParamMapKey)},
      {1, &(ret), sizeof(int32_t)},
      {2, &(pd_subsampling_param), sizeof(int32_t)},
      {3, &(map_db_path), sizeof(map_db_path)},
      {4, &(param_db_path), sizeof(param_db_path)},
  };

  NS3A::IAfAssist::ParamGroup group = {sizeof(units) / sizeof(*units),
                                       &units[0]};
  if (m_pAFAssistAlgo) {
    m_pAFAssistAlgo->Process(NS3A::IAfAssist::PD_SET_PARAM_MAP_KEY_ORG, &group,
                             sizeof(group));
    AFASST_LOGD(
        "[%s] dev(%d), MapKey : SensorIDPD(0x%x) ActionIDPD(%d) "
        "ProjectIDPD(%d) SensorModeIDPD(%d) CustomIDPD(%d) "
        "AppIDPD(%d) CameraModuleIDPD(%d) CustomFeatureIDPD(%d) "
        "Path(%s) Map(%s) Param(%s)",
        __FUNCTION__, m_sensor_dev, paramMapKey.db_SensorIDPD,
        paramMapKey.db_ActionIDPD, paramMapKey.db_ProjectIDPD,
        paramMapKey.db_SensorModeIDPD, paramMapKey.db_CustomIDPD,
        paramMapKey.db_AppIDPD, paramMapKey.db_CameraModuleIDPD,
        paramMapKey.db_CustomFeatureIDPD, tuning_db_path, map_db_path,
        param_db_path);

    if (pd_subsampling_param != -1) {
      AFASST_LOGD("[%s] dev(%d), PD subsampling (%d->%d)", __FUNCTION__,
                  m_sensor_dev, m_run_pd_by_subsampling, pd_subsampling_param);
      m_run_pd_by_subsampling = pd_subsampling_param;
    }
  }

  return ret;
}

uint16_t* AfAssistFlow::ConvPDPixels(uint32_t stat_type,
                                     uint32_t vc_buf_size,
                                     uint32_t vc_buf_stride,
                                     const uint8_t* vc_buf_ptr,
                                     uint32_t vc_buf_feat) {
  uint32_t pd_buf_idx = 0;
  struct pd_map_info* p_map_info = nullptr;

  for (uint32_t j = 0; j < 4; j++) {
    if (m_pd_buf_vc[j] == vc_buf_feat) {
      pd_buf_idx = j;
      break;
    }
  }

  for (uint32_t j = 0; j < 4; j++) {
    auto& map_info = m_pw_hw_info.pd_block_info.map_info[j];
    if ((vc_buf_feat == map_info.vc_feature) ||
        ((map_info.vc_feature == 0) && (map_info.pd_pattern > 0))) {
      p_map_info = &m_pw_hw_info.pd_block_info.map_info[j];
      break;
    }
  }

  if (p_map_info) {
    if (stat_type == 2) {
      if (p_map_info->pd_pattern == 2) {
        uint32_t r_fist = (p_map_info->pd_order[0] == 1) ? 1 : 0;
        uint16_t* l_buf = m_pd_buf_ptr[pd_buf_idx];
        uint16_t* r_buf = m_pd_buf_ptr[pd_buf_idx] + (m_pd_buf_sz / 2);
        uint32_t xsz = m_pd_buf_xsz;
        uint32_t ysz = m_pd_buf_ysz / 2;
        uint32_t stride = vc_buf_stride / sizeof(uint16_t);

        // mirror
        if (m_pw_hw_info.pd_block_info.mirror_flip & 0x1) {
          r_fist = (r_fist == 1) ? 0 : 1;
        }

        const uint16_t* ptr = reinterpret_cast<const uint16_t*>(vc_buf_ptr);
        const uint16_t* p_raw = nullptr;
        uint32_t x, y;
        for (y = 0; y < ysz; y++) {
          p_raw = ptr;
          for (x = 0; x < xsz; x++) {
            if (r_fist) {
              *r_buf++ = *p_raw++;
              *l_buf++ = *p_raw++;
            } else {
              *l_buf++ = *p_raw++;
              *r_buf++ = *p_raw++;
            }
          }
          ptr += stride;
        }
      } else if (p_map_info->pd_pattern == 3 && p_map_info->pd_repetition > 1) {
        uint16_t* l_buf = m_pd_buf_ptr[pd_buf_idx];
        uint16_t* r_buf = m_pd_buf_ptr[pd_buf_idx] + (m_pd_buf_sz / 2);
        uint32_t xsz = m_pd_buf_xsz;
        uint32_t ysz = m_pd_buf_ysz;
        uint32_t stride = vc_buf_stride / sizeof(uint16_t);
        uint32_t lr_list[16];
        uint32_t rept = p_map_info->pd_repetition;

        // flip
        if (m_pw_hw_info.pd_block_info.mirror_flip & 0x2) {
          uint32_t flip_ofs = rept - 1;
          for (uint32_t i = 0; i < rept; i++) {
            lr_list[i] = p_map_info->pd_order[flip_ofs - i];
          }
        } else {
          for (uint32_t i = 0; i < rept; i++) {
            lr_list[i] = p_map_info->pd_order[i];
          }
        }

        const uint16_t* ptr = reinterpret_cast<const uint16_t*>(vc_buf_ptr);
        const uint16_t* p_raw = nullptr;
        uint32_t x, y, z;
        for (y = 0; y < ysz; y += rept) {
          for (z = 0; z < rept; z++) {
            p_raw = ptr;
            if (lr_list[z] == 0) {
              for (x = 0; x < xsz; x++) {
                *l_buf++ = *p_raw++;
              }
            } else {
              for (x = 0; x < xsz; x++) {
                *r_buf++ = *p_raw++;
              }
            }
            ptr += stride;
          }
        }
      }
    } else {
      if (p_map_info->pd_pattern == 2) {
        uint32_t r_fist = (p_map_info->pd_order[0] == 1) ? 1 : 0;
        uint16_t* l_buf = m_pd_buf_ptr[pd_buf_idx];
        uint16_t* r_buf =
            m_pd_buf_ptr[pd_buf_idx] + (m_pd_buf_xsz * m_pd_buf_ysz / 2);
        uint32_t xsz = m_pd_buf_xsz * 10 / 8;
        uint32_t ysz = m_pd_buf_ysz;

        // mirror
        if (m_pw_hw_info.pd_block_info.mirror_flip & 0x1) {
          r_fist = (r_fist == 1) ? 0 : 1;
        }

        const uint8_t* ptr = vc_buf_ptr;
        const uint8_t* p_raw = nullptr;
        uint32_t x, y;
        for (y = 0; y < ysz; y++) {
          p_raw = ptr;
          for (x = 0; x < xsz; x += 5) {
            uint8_t val0 = *(p_raw++);
            uint8_t val1 = *(p_raw++);
            uint8_t val2 = *(p_raw++);
            uint8_t val3 = *(p_raw++);
            uint8_t val4 = *(p_raw++);

            if (r_fist) {
              *r_buf++ = (((val0)&0xFF) | ((val1 << 8) & 0x300));
              *l_buf++ = (((val1 >> 2) & 0x3F) | ((val2 << 6) & 0x3C0));
              *r_buf++ = (((val2 >> 4) & 0x0F) | ((val3 << 4) & 0x3F0));
              *l_buf++ = (((val3 >> 6) & 0x03) | ((val4 << 2) & 0x3FC));
            } else {
              *l_buf++ = (((val0)&0xFF) | ((val1 << 8) & 0x300));
              *r_buf++ = (((val1 >> 2) & 0x3F) | ((val2 << 6) & 0x3C0));
              *l_buf++ = (((val2 >> 4) & 0x0F) | ((val3 << 4) & 0x3F0));
              *r_buf++ = (((val3 >> 6) & 0x03) | ((val4 << 2) & 0x3FC));
            }
          }
          ptr += vc_buf_stride;
        }
      } else if (p_map_info->pd_pattern == 3 && p_map_info->pd_repetition > 1) {
        uint16_t* l_buf = m_pd_buf_ptr[pd_buf_idx];
        uint16_t* r_buf =
            m_pd_buf_ptr[pd_buf_idx] + (m_pd_buf_xsz * m_pd_buf_ysz / 2);
        uint32_t xsz = m_pd_buf_xsz * 10 / 8;
        uint32_t ysz = m_pd_buf_ysz;
        uint32_t lr_list[16];
        uint32_t rept = p_map_info->pd_repetition;

        // flip
        if (m_pw_hw_info.pd_block_info.mirror_flip & 0x2) {
          uint32_t flip_ofs = rept - 1;
          for (uint32_t i = 0; i < rept; i++) {
            lr_list[i] = p_map_info->pd_order[flip_ofs - i];
          }
        } else {
          for (uint32_t i = 0; i < rept; i++) {
            lr_list[i] = p_map_info->pd_order[i];
          }
        }

        const uint8_t* ptr = vc_buf_ptr;
        const uint8_t* p_raw = nullptr;
        uint32_t x, y, z;
        for (y = 0; y < ysz; y += rept) {
          for (z = 0; z < rept; z++) {
            p_raw = ptr;
            if (lr_list[z] == 0) {
              for (x = 0; x < xsz; x += 5) {
                uint8_t val0 = *(p_raw++);
                uint8_t val1 = *(p_raw++);
                uint8_t val2 = *(p_raw++);
                uint8_t val3 = *(p_raw++);
                uint8_t val4 = *(p_raw++);

                *l_buf++ = (((val0)&0xFF) | ((val1 << 8) & 0x300));
                *l_buf++ = (((val1 >> 2) & 0x3F) | ((val2 << 6) & 0x3C0));
                *l_buf++ = (((val2 >> 4) & 0x0F) | ((val3 << 4) & 0x3F0));
                *l_buf++ = (((val3 >> 6) & 0x03) | ((val4 << 2) & 0x3FC));
              }
            } else {
              for (x = 0; x < xsz; x += 5) {
                uint8_t val0 = *(p_raw++);
                uint8_t val1 = *(p_raw++);
                uint8_t val2 = *(p_raw++);
                uint8_t val3 = *(p_raw++);
                uint8_t val4 = *(p_raw++);

                *r_buf++ = (((val0)&0xFF) | ((val1 << 8) & 0x300));
                *r_buf++ = (((val1 >> 2) & 0x3F) | ((val2 << 6) & 0x3C0));
                *r_buf++ = (((val2 >> 4) & 0x0F) | ((val3 << 4) & 0x3F0));
                *r_buf++ = (((val3 >> 6) & 0x03) | ((val4 << 2) & 0x3FC));
              }
            }
            ptr += vc_buf_stride;
          }
        }
      }
    }
  }

  return m_pd_buf_ptr[pd_buf_idx];
}

int32_t AfAssistFlow::Calculate(const struct mtk_statistic_pd& pd_data,
                                struct analysis_data* pAnalysisData) {
  int32_t ret = 0;

  if (pAnalysisData == nullptr) {
    return ret;
  }

  struct afasst_af_info& af_info = pAnalysisData->af_info;
  struct afasst_aiseg_info& aiseg_info = pAnalysisData->aiseg_info;

  AF_ASSIST_CALC_INPUT_T afasst_calc_in;
  AF_ASSIST_RESULT_OUTPUT_T afasst_result_out;

  memset(&afasst_calc_in, 0, sizeof(AF_ASSIST_CALC_INPUT_T));
  memset(&afasst_result_out, 0, sizeof(AF_ASSIST_RESULT_OUTPUT_T));

  if (pd_data.pd_stat_num == 0)
    return ret;

  afasst_calc_in.u4BufListNum = 0;

  if (pd_data.pd_stat[0].stat_type == 1) {
    afasst_calc_in.sBufList[0].i4Width = pd_data.pd_stat[0].w;
    afasst_calc_in.sBufList[0].i4Height = pd_data.pd_stat[0].h;
    afasst_calc_in.sBufList[0].i4Stride = pd_data.pd_stat[0].stride;
    afasst_calc_in.sBufList[0].i4RawHeight = pd_data.pd_stat[0].raw_h;
    afasst_calc_in.sBufList[0].pVa = pd_data.pd_stat[0].raw_data;
    afasst_calc_in.u4BufListNum++;
  } else {
    if (m_pAfAsstBufMgr) {
      uint16_t* ptrConvertedLRBuf = nullptr;
      uint32_t PDXsz, PDYsz, PDBufSz;

      ptrConvertedLRBuf = m_pAfAsstBufMgr->ConvertPDBufFormat(
          pd_data.pd_stat[0].size, pd_data.pd_stat[0].stride,
          reinterpret_cast<const uint8_t*>(pd_data.pd_stat[0].raw_data),
          10 /*m_sPDOHWInfo.u4BitDepth*/);
      m_pAfAsstBufMgr->GetLRBufferInfo(PDXsz, PDYsz, PDBufSz);

      afasst_calc_in.sBufList[0].i4Width = PDXsz;  // * 2; /* 1 pixel/2bytes */
      afasst_calc_in.sBufList[0].i4Height = PDYsz;
      afasst_calc_in.sBufList[0].i4RawHeight = PDYsz / 2;
      afasst_calc_in.sBufList[0].i4Stride = PDXsz * sizeof(uint16_t);
      afasst_calc_in.sBufList[0].pVa =
          reinterpret_cast<const void*>(ptrConvertedLRBuf);
      afasst_calc_in.u4BufListNum++;
    } else {
      afasst_calc_in.sBufList[0].i4Width = m_pd_buf_xsz;
      afasst_calc_in.sBufList[0].i4Height = m_pd_buf_ysz;
      afasst_calc_in.sBufList[0].i4Stride = m_pd_buf_xsz * 2;
      afasst_calc_in.sBufList[0].i4RawHeight = m_pd_buf_ysz / 2;
      afasst_calc_in.sBufList[0].pVa =
          reinterpret_cast<const void*>(ConvPDPixels(
              pd_data.pd_stat[0].stat_type, pd_data.pd_stat[0].size,
              pd_data.pd_stat[0].stride,
              reinterpret_cast<const uint8_t*>(pd_data.pd_stat[0].raw_data),
              pd_data.pd_stat[0].vc_feature));
      afasst_calc_in.u4BufListNum++;
    }
  }
  afasst_calc_in.sBufList[0].i4VCIdx = pd_data.pd_stat[0].vc_feature;

  for (uint32_t i = 1; i < pd_data.pd_stat_num; i++) {
    if (pd_data.pd_stat[i].stat_type == 1) {
      afasst_calc_in.sBufList[i].i4Width = pd_data.pd_stat[i].w;
      afasst_calc_in.sBufList[i].i4Height = pd_data.pd_stat[i].h;
      afasst_calc_in.sBufList[i].i4Stride = pd_data.pd_stat[i].stride;
      afasst_calc_in.sBufList[i].i4RawHeight = pd_data.pd_stat[i].raw_h;
      afasst_calc_in.sBufList[i].pVa = pd_data.pd_stat[i].raw_data;
      afasst_calc_in.u4BufListNum++;
    } else {
      if (m_pAfAsstBufMgr) {
        struct NSCamAfAsst::sparse_pd_buf_in_fmt info_in;
        struct NSCamAfAsst::sparse_pd_buf_out_fmt res_out;

        info_in.vc_feature = pd_data.pd_stat[i].vc_feature;
        info_in.stride = pd_data.pd_stat[i].stride;
        info_in.size = pd_data.pd_stat[i].size;
        info_in.buf_ptr =
            reinterpret_cast<const uint8_t*>(pd_data.pd_stat[i].raw_data);
        info_in.bit_depth = 10;

        if (m_pAfAsstBufMgr->SendCommand(
                NSCamAfAsst::kBufMgrCmd_ConvSparePDBufFmt,
                reinterpret_cast<void*>(&info_in),
                reinterpret_cast<void*>(&res_out))) {
          afasst_calc_in.sBufList[i].i4Width = res_out.width;
          afasst_calc_in.sBufList[i].i4Height = res_out.height;
          afasst_calc_in.sBufList[i].i4Stride =
              res_out.width * sizeof(uint16_t);
          afasst_calc_in.sBufList[i].pVa =
              reinterpret_cast<const void*>(res_out.lr_buf_ptr);
          afasst_calc_in.u4BufListNum++;
        }
      } else {
        afasst_calc_in.sBufList[i].i4Width = m_pd_buf_xsz;
        afasst_calc_in.sBufList[i].i4Height = m_pd_buf_ysz;
        afasst_calc_in.sBufList[i].i4Stride = m_pd_buf_xsz * 2;
        afasst_calc_in.sBufList[i].i4RawHeight = m_pd_buf_ysz / 2;
        afasst_calc_in.sBufList[i].pVa =
            reinterpret_cast<const void*>(ConvPDPixels(
                pd_data.pd_stat[i].stat_type, pd_data.pd_stat[i].size,
                pd_data.pd_stat[i].stride,
                reinterpret_cast<const uint8_t*>(pd_data.pd_stat[i].raw_data),
                pd_data.pd_stat[i].vc_feature));
        afasst_calc_in.u4BufListNum++;
      }
    }
    afasst_calc_in.sBufList[i].i4VCIdx = pd_data.pd_stat[i].vc_feature;
  }

  if (m_debug_pd_dump) {
    for (uint32_t i = 0; i < afasst_calc_in.u4BufListNum; i++) {
      char fileName[256];
      FILE* fp = nullptr;
      int len = 0;
      uint32_t data_size = afasst_calc_in.sBufList[i].i4Stride *
                           afasst_calc_in.sBufList[i].i4Height;

      len = snprintf(fileName, sizeof(char) * 256,
                     "/data/vendor/pdo/0x%x_%05d_cvtBuf_"
                     "0x%x_size_0x%x_stride_0x%x_pixelNumX_%d_pixelNumY_%"
                     "d_sofTS_%" PRId64 "_expTime_%" PRIu64
                     "_curLens_%d_%" PRIu64 "_preLens_%d_%" PRIu64 ".raw",
                     m_sensor_id, pAnalysisData->magic_number,
                     afasst_calc_in.sBufList[i].i4VCIdx, data_size,
                     afasst_calc_in.sBufList[i].i4Stride,
                     afasst_calc_in.sBufList[i].i4Width,
                     afasst_calc_in.sBufList[i].i4Height, pd_data.timestamp,
                     pAnalysisData->exposure_time,
                     pAnalysisData->lens_info.focus_pos,
                     pAnalysisData->lens_info.timestamp,
                     pAnalysisData->lens_info.prev_focus_pos,
                     pAnalysisData->lens_info.prev_timestamp);
      if (len > 0) {
        fp = fopen(fileName, "w");
      }
      if (fp) {
        AFASST_LOGD("dump file : %s", fileName);
        if (fwrite(afasst_calc_in.sBufList[i].pVa, 1, data_size, fp) !=
            data_size) {
          AFASST_LOGD("[%s] fwrite fail", __FUNCTION__);
        }
        if (fclose(fp) != 0) {
          AFASST_LOGD("[%s] fclose fail ", __FUNCTION__);
        }
        fp = nullptr;
      } else {
        AFASST_LOGW("[%s] can not dump cvtBuf to %s !!", __FUNCTION__,
                    fileName);
      }
    }
  }
  if (pAnalysisData->dbg_verif_dump_raw) {
    for (uint32_t p = 0; p < pd_data.pd_stat_num; p++) {
#define FILE_NAME_BUFFER_SIZE 256
      int32_t _dmpBuf_Xsz = afasst_calc_in.sBufList[p].i4Stride;
      int32_t _dmpBuf_Ysz = afasst_calc_in.sBufList[p].i4RawHeight;
      int32_t _dmpBuf_Sz = _dmpBuf_Xsz * _dmpBuf_Ysz;
      const void* _dmpBuf_Ptr = nullptr;
      char fileName[FILE_NAME_BUFFER_SIZE];
      FILE* fp = nullptr;
      int len = 0;

      // dump R buffer
      {
        len = snprintf(
            fileName, FILE_NAME_BUFFER_SIZE,
            "/data/vendor/pdo/%s/0x%04x_#%d_vc_0x%x_size_0x%x_stride_0x%x_"
            "pixelNumX_%d_pixelNumY_%d_curLens_%d_%" PRIu64
            "_preLens_%d_%" PRIu64 "_R_%d.raw",
            pAnalysisData->dbg_verif_dump_ts, m_sensor_id,
            pAnalysisData->magic_number, afasst_calc_in.sBufList[p].i4VCIdx,
            _dmpBuf_Sz, _dmpBuf_Xsz, (_dmpBuf_Xsz / 2), _dmpBuf_Ysz,
            pAnalysisData->lens_info.focus_pos,
            pAnalysisData->lens_info.timestamp,
            pAnalysisData->lens_info.prev_focus_pos,
            pAnalysisData->lens_info.prev_timestamp,
            pAnalysisData->dbg_verif_dump_raw);
        if (len > 0) {
          fp = fopen(fileName, "w");
        }
        if (fp) {
          AFASST_LOGD("[%s] dump R file : %s", __FUNCTION__, fileName);
          _dmpBuf_Ptr = afasst_calc_in.sBufList[p].pVa;
          if (fwrite(_dmpBuf_Ptr, 1, _dmpBuf_Sz, fp) != _dmpBuf_Sz) {
            AFASST_LOGD("[%s] fwrite fail", __FUNCTION__);
          }
          if (fclose(fp) != 0) {
            AFASST_LOGD("[%s] fclose fail ", __FUNCTION__);
          }
          fp = nullptr;
        } else {
          AFASST_LOGW("[%s] can not dump R buffer to %s !!", __FUNCTION__,
                      fileName);
        }
      }

      // dump L buffer
      {
        len = snprintf(
            fileName, FILE_NAME_BUFFER_SIZE,
            "/data/vendor/pdo/%s/0x%04x_#%d_vc_0x%x_size_0x%x_stride_0x%x_"
            "pixelNumX_%d_pixelNumY_%d_curLens_%d_%" PRIu64
            "_preLens_%d_%" PRIu64 "_L_%d.raw",
            pAnalysisData->dbg_verif_dump_ts, m_sensor_id,
            pAnalysisData->magic_number, afasst_calc_in.sBufList[p].i4VCIdx,
            _dmpBuf_Sz, _dmpBuf_Xsz, (_dmpBuf_Xsz / 2), _dmpBuf_Ysz,
            pAnalysisData->lens_info.focus_pos,
            pAnalysisData->lens_info.timestamp,
            pAnalysisData->lens_info.prev_focus_pos,
            pAnalysisData->lens_info.prev_timestamp,
            pAnalysisData->dbg_verif_dump_raw);
        if (len > 0) {
          fp = fopen(fileName, "w");
        }
        if (fp) {
          AFASST_LOGD("[%s] dump L file : %s", __FUNCTION__, fileName);
          const char* _cvtBuf_Ptr =
              reinterpret_cast<const char*>(afasst_calc_in.sBufList[p].pVa) +
              _dmpBuf_Sz;
          _dmpBuf_Ptr = reinterpret_cast<const void*>(_cvtBuf_Ptr);
          if (fwrite(_dmpBuf_Ptr, 1, _dmpBuf_Sz, fp) != _dmpBuf_Sz) {
            AFASST_LOGD("[%s] fwrite fail", __FUNCTION__);
          }
          if (fclose(fp) != 0) {
            AFASST_LOGD("[%s] fclose fail ", __FUNCTION__);
          }
          fp = nullptr;
        } else {
          AFASST_LOGW("[%s] can not dump L buffer to %s !!", __FUNCTION__,
                      fileName);
        }
      }
    }
  }

  if (afasst_calc_in.u4BufListNum == 0)
    return 0;

  afasst_calc_in.u4AfAssistMode = 0;
  int32_t subsampling = 1;
  if (m_run_pd_by_subsampling > 1) {
    subsampling = m_run_pd_by_subsampling;
  }

  if (pAnalysisData->is_subsample_mode) {
    if (pAnalysisData->is_subsample_calc) {
      afasst_calc_in.u4AfAssistMode = 0x1;
    } else {
      /* skip algo calculation, keep previous result */
      return ret;
    }
  } else if (subsampling == 1) {
    afasst_calc_in.u4AfAssistMode = 0x1;
  } else { /* subsampling flow */
    int32_t n_count = subsampling - 1;
    if ((m_run_pd_count & n_count) == n_count) {
      afasst_calc_in.u4AfAssistMode = 0x1;
    }
  }
  m_run_pd_count++;

  if (afasst_calc_in.u4AfAssistMode) {
    int32_t support_ai = 1;
    if (pAnalysisData->is_master_dev != -1 && m_run_ai_by_preview_cam) {
      if (pAnalysisData->is_master_dev == 0) {
        support_ai = 0;
      }
    }
    if (support_ai) {
      afasst_calc_in.u4AfAssistMode |= 0x10;
    }
  }

  afasst_calc_in.u4MagicNumber = pAnalysisData->magic_number;
  afasst_calc_in.u8BufFrmId = pd_data.drv_frame_id;

  afasst_calc_in.u4DataNumber = m_run_pd_count;
  afasst_calc_in.u4FlexibleWinNum = af_info.afasst_roi_num;
  for (uint32_t i = 0; i < af_info.afasst_roi_num; i++) {
    afasst_calc_in.sFlexibleWin[i].bEnMD = af_info.afasst_roi_info[i].md_enable;
    afasst_calc_in.sFlexibleWin[i].i4RoiID = af_info.afasst_roi_info[i].roi_id;
    afasst_calc_in.sFlexibleWin[i].i4X = af_info.afasst_roi_info[i].roi.x;
    afasst_calc_in.sFlexibleWin[i].i4Y = af_info.afasst_roi_info[i].roi.y;
    afasst_calc_in.sFlexibleWin[i].i4W = af_info.afasst_roi_info[i].roi.width;
    afasst_calc_in.sFlexibleWin[i].i4H = af_info.afasst_roi_info[i].roi.height;
    afasst_calc_in.sFlexibleWin[i].sAFType =
        (eAF_ROI_TYPE_T)af_info.afasst_roi_info[i].type;
    afasst_calc_in.u4FlexibleLensPos[i] = pAnalysisData->adpt_comp_pos[i];
  }
  afasst_calc_in.sFdRoiInfo.i4X = af_info.afasst_fd_info.x;
  afasst_calc_in.sFdRoiInfo.i4Y = af_info.afasst_fd_info.y;
  afasst_calc_in.sFdRoiInfo.i4W = af_info.afasst_fd_info.width;
  afasst_calc_in.sFdRoiInfo.i4H = af_info.afasst_fd_info.height;
  afasst_calc_in.sFdRoiInfo.i4RIP = af_info.afasst_fd_info.rip;
  afasst_calc_in.sFixedWin.i4X = af_info.afasst_fixed_roi.x;
  afasst_calc_in.sFixedWin.i4Y = af_info.afasst_fixed_roi.y;
  afasst_calc_in.sFixedWin.i4W = af_info.afasst_fixed_roi.width;
  afasst_calc_in.sFixedWin.i4H = af_info.afasst_fixed_roi.height;
  afasst_calc_in.sFixedWin.i4SubBlkX = af_info.afasst_fixed_roi.sub_blk_x;
  afasst_calc_in.sFixedWin.i4SubBlkY = af_info.afasst_fixed_roi.sub_blk_y;

  // TBD
  afasst_calc_in.i4CurLensPos = pAnalysisData->lens_info.focus_pos;
  afasst_calc_in.i4MinLensPos = af_info.search_range_inf;
  afasst_calc_in.i4MaxLensPos = af_info.search_range_mac;
  afasst_calc_in.i4AFSearchState = af_info.is_af_search;
  afasst_calc_in.i4AFBitDepth = pAnalysisData->vcm_bit_depth;
  // TBD
  afasst_calc_in.bIsFace = 0;
  afasst_calc_in.i4SensorAGain = pAnalysisData->afe_gain;
  afasst_calc_in.i4ISO = pAnalysisData->iso;
  afasst_calc_in.i8ExposureTime = pAnalysisData->exposure_time;
  afasst_calc_in.i4LV = pAnalysisData->lv;
  // TBD
  afasst_calc_in.i4OBC[0] = 0;
  // TBD
  afasst_calc_in.i4GmvX = 0;
  afasst_calc_in.i4GmvY = 0;
  afasst_calc_in.i4GmvConfX = 0;
  afasst_calc_in.i4GmvConfY = 0;
  afasst_calc_in.i4GmvMax = 0;
  afasst_calc_in.i4Gyro[0] = pAnalysisData->gyro_data[0];
  afasst_calc_in.i4Gyro[1] = pAnalysisData->gyro_data[1];
  afasst_calc_in.i4Gyro[2] = pAnalysisData->gyro_data[2];
  afasst_calc_in.u4GyroScale = pAnalysisData->gyro_scale;

  // AI Seg
  /*
  aiseg_info.enable_status;
  aiseg_info.request_id;
  aiseg_info.buffer_width;
  aiseg_info.buffer_height;
  aiseg_info.buffer_size;
  aiseg_info.semantic_class;
  aiseg_info.person_class;
  aiseg_info.coordinate_x;
  aiseg_info.coordinate_y;
  aiseg_info.coordinate_width;
  aiseg_info.coordinate_height;
  aiseg_info.semantic_addr;
  aiseg_info.person_addr;
  */

  if (m_debug_enable) {
    std::string input_info_str;
    char str_tmp[512];
    int len = 0;

    len = snprintf(str_tmp, sizeof(str_tmp),
                   "[%s] dev(%d), #(%d) @Mode:%d @BufList:%d ", __FUNCTION__,
                   m_sensor_dev, afasst_calc_in.u4MagicNumber,
                   afasst_calc_in.u4AfAssistMode, afasst_calc_in.u4BufListNum);
    if (len > 0) {
      input_info_str = input_info_str + str_tmp;
    }
    for (uint32_t i = 0; i < afasst_calc_in.u4BufListNum; i++) {
      len = snprintf(str_tmp, sizeof(str_tmp), "#%d/%d/%d/%d/%d/%d/%p ", i,
                     afasst_calc_in.sBufList[i].i4VCIdx,
                     afasst_calc_in.sBufList[i].i4Width,
                     afasst_calc_in.sBufList[i].i4Height,
                     afasst_calc_in.sBufList[i].i4Stride,
                     afasst_calc_in.sBufList[i].i4RawHeight,
                     afasst_calc_in.sBufList[i].pVa);
      if (len > 0) {
        input_info_str = input_info_str + str_tmp;
      }
    }
    AFASST_LOGD("%s", input_info_str.c_str());
  }

  NS3A::IAfAssist::ParamUnit units[] = {
      {0, &(afasst_calc_in), sizeof(AF_ASSIST_CALC_INPUT_T)},
      {1, &(afasst_result_out), sizeof(AF_ASSIST_RESULT_OUTPUT_T)},
      {2, &(ret), sizeof(ret)},
      {3, &(pAnalysisData->fixed_comp_pos[0]), sizeof(int32_t) * 512},
  };
  NS3A::IAfAssist::ParamGroup group = {sizeof(units) / sizeof(*units),
                                       &units[0]};
  m_pAFAssistAlgo->Process(NS3A::IAfAssist::CALCULATE, &group, sizeof(group));
  if (1 /*ret != E_3A_ERR*/) {
    std::lock_guard<std::mutex> autoLock(m_lock);
    for (uint32_t j = 0; j < AF_ASSIST_TYPE_NUM; ++j) {
      AF_ASSIST_RES_T* p_afasst_result = &afasst_result_out.sAfAssistResult[j];
      // set output data puffer.
      m_pd_res_pkg[j].magic_number = p_afasst_result->u4MagicNumber;
      m_pd_res_pkg[j].data_number = p_afasst_result->u4DataNumber;
      m_pd_res_pkg[j].drv_frame_id = p_afasst_result->u8BufFrmId;
      m_pd_res_pkg[j].last_drv_frame_id = p_afasst_result->u8RetLastBufFrmId;
      m_pd_res_pkg[j].data_valid = p_afasst_result->u4DataValid;

      /* if (p_afasst_result->u4DataValid == 0) {
        m_pd_res_pkg[j].roi_number = 0;
        m_pd_res_pkg[j].updated = MFALSE;
        continue;
      } */

      m_pd_res_pkg[j].roi_number = p_afasst_result->u4FlexibleWinNum;
      for (uint32_t i = 0; i < p_afasst_result->u4FlexibleWinNum; i++) {
        struct pd_flexible_roi_result* p_roi_result =
            &m_pd_res_pkg[j].roi_result[i];
        AF_ASSIST_CALC_FLEXIBLE_RESULT_T* pFlexibleResult =
            &p_afasst_result->sFlexibleResult[i];

        p_roi_result->cur_focus_pos = pFlexibleResult->i4CurLensPos;
        p_roi_result->targ_focus_pos = pFlexibleResult->i4TarLensPos;
        p_roi_result->confidence = pFlexibleResult->i4ConfidenceLevel;
        p_roi_result->confidence_level = pFlexibleResult->i4ConfidenceLevel;
        p_roi_result->phase_difference =
            (int32_t)(pFlexibleResult->fPdValue * 1000);
        p_roi_result->saturation_percent = pFlexibleResult->i4SatPercent;
        p_roi_result->confidence_ext = pFlexibleResult->i4ConfidenceExt;
        p_roi_result->roi_info.type = pFlexibleResult->sFlexibleWin.sAFType;
        p_roi_result->roi_info.md_enable = pFlexibleResult->sFlexibleWin.bEnMD;
        p_roi_result->roi_info.roi_id = pFlexibleResult->sFlexibleWin.i4RoiID;
        p_roi_result->roi_info.roi.x = pFlexibleResult->sFlexibleWin.i4X;
        p_roi_result->roi_info.roi.y = pFlexibleResult->sFlexibleWin.i4Y;
        p_roi_result->roi_info.roi.width = pFlexibleResult->sFlexibleWin.i4W;
        p_roi_result->roi_info.roi.height = pFlexibleResult->sFlexibleWin.i4H;
        p_roi_result->roi_info.roi.info = 0;
        p_roi_result->conf_idx[0] = pFlexibleResult->i4Reserve[0];
        p_roi_result->conf_idx[1] = pFlexibleResult->i4Reserve[1];

        if (pFlexibleResult->sFlexibleWin.bEnMD) {
          p_roi_result->md_detected = pFlexibleResult->bMDDetected;
          p_roi_result->bg_targ.targ_pos = pFlexibleResult->sBg.i4TargPos;
          p_roi_result->bg_targ.conf_lvl = pFlexibleResult->sBg.i4ConfLvl;
          p_roi_result->bg_targ.sat_rat = pFlexibleResult->sBg.i4SatRat;
          p_roi_result->bg_targ.conf_ext = pFlexibleResult->sBg.i4ConfExt;
          p_roi_result->fg_targ.targ_pos = pFlexibleResult->sFg.i4TargPos;
          p_roi_result->fg_targ.conf_lvl = pFlexibleResult->sFg.i4ConfLvl;
          p_roi_result->fg_targ.sat_rat = pFlexibleResult->sFg.i4SatRat;
          p_roi_result->fg_targ.conf_ext = pFlexibleResult->sFg.i4ConfExt;

          memcpy(p_roi_result->md_map.map, pFlexibleResult->sMap.u4Map,
                 8 * sizeof(uint32_t));
          p_roi_result->md_map.map_x_num = pFlexibleResult->sMap.i4MapXNum;
          p_roi_result->md_map.map_y_num = pFlexibleResult->sMap.i4MapYNum;
          p_roi_result->md_map.sbj_area_conf =
              pFlexibleResult->sMap.i4SbjAreaConf;
        }
        m_pd_res_pkg[j].algo_type = pFlexibleResult->i4AlgoType;

        if (m_debug_enable) {
          std::string handle_str;
          char str_tmp[512];
          int len = 0;

          len = snprintf(
              str_tmp, sizeof(str_tmp),
              "[%s] dev(%d), #(%d) handleAFS(%d:%d) win:%2d CL:%" PRIu64
              " "
              "DAC:%4d->%4d PD:%" PRId64
              " SatPercent:%3d ConfExt:%d "
              "ROI:[x(%4d),y(%4d),w(%4d),h(%4d),type(%d)] MDEn:(%d) MDDet(%d)",
              __FUNCTION__, m_sensor_dev, m_pd_res_pkg[j].magic_number, j,
              m_pd_res_pkg[j].algo_type, i, p_roi_result->confidence_level,
              p_roi_result->cur_focus_pos, p_roi_result->targ_focus_pos,
              p_roi_result->phase_difference, p_roi_result->saturation_percent,
              p_roi_result->confidence_ext, p_roi_result->roi_info.roi.x,
              p_roi_result->roi_info.roi.y, p_roi_result->roi_info.roi.width,
              p_roi_result->roi_info.roi.height, p_roi_result->roi_info.type,
              p_roi_result->roi_info.md_enable, p_roi_result->md_detected);
          if (len > 0) {
            handle_str = handle_str + str_tmp;
          }
          if (p_roi_result->roi_info.md_enable) {
            len = snprintf(
                str_tmp, sizeof(str_tmp),
                "BG:[TarPos(%d),ConfLv(%d),SatRat(%d),ConfExt(%d)] "
                "FG:[TarPos(%d),ConfLv(%d),SatRat(%d),ConfExt(%d)]",
                p_roi_result->bg_targ.targ_pos, p_roi_result->bg_targ.conf_lvl,
                p_roi_result->bg_targ.sat_rat, p_roi_result->bg_targ.conf_ext,
                p_roi_result->fg_targ.targ_pos, p_roi_result->fg_targ.conf_lvl,
                p_roi_result->fg_targ.sat_rat, p_roi_result->fg_targ.conf_ext);
            if (len > 0) {
              handle_str = handle_str + str_tmp;
            }
          }
          if (m_pd_res_pkg[j].algo_type != 0)
            AFASST_LOGD("%s", handle_str.c_str());
        }
      }

      struct pd_mdot_result& mdot_res = m_pd_res_pkg[j].mdot_res;
      AF_ASSIST_MDOT_RESULT_T& sMDOTResult = p_afasst_result->sMDOTResult;

      memcpy(mdot_res.map, sMDOTResult.u4Map, 8 * sizeof(uint32_t));
      mdot_res.map_width = sMDOTResult.i4MapWidth;
      mdot_res.map_height = sMDOTResult.i4MapHeight;
      mdot_res.sbj_lens_pos = sMDOTResult.i4SbjLensPos;
      mdot_res.sbj_lens_pos_conf = sMDOTResult.i4SbjLensPosConf;
      mdot_res.sbj_area_conf = sMDOTResult.i4SbjAreaConf;
      mdot_res.active.x0 = sMDOTResult.sActive.i4X0;
      mdot_res.active.y0 = sMDOTResult.sActive.i4Y0;
      mdot_res.active.x1 = sMDOTResult.sActive.i4X1;
      mdot_res.active.y1 = sMDOTResult.sActive.i4Y1;
      mdot_res.subject.x0 = sMDOTResult.sSubject.i4X0;
      mdot_res.subject.y0 = sMDOTResult.sSubject.i4Y0;
      mdot_res.subject.x1 = sMDOTResult.sSubject.i4X1;
      mdot_res.subject.y1 = sMDOTResult.sSubject.i4Y1;
      mdot_res.sbj_area_conf = sMDOTResult.i4SbjAreaConf;
      mdot_res.sbj_en = sMDOTResult.i4SbjEn;

      if (m_debug_enable) {
        AFASST_LOGD("MDOT_SRC(LTRB/cv/en/dac/conf):%d %d %d %d %d %d %d %d\n",
                    mdot_res.subject.x0, mdot_res.subject.y0,
                    mdot_res.subject.x1, mdot_res.subject.y1,
                    mdot_res.sbj_area_conf, mdot_res.sbj_en,
                    mdot_res.sbj_lens_pos, mdot_res.sbj_lens_pos_conf);
      }

      AF_ASSIST_CALC_FIXED_RESULT_T& sFixedResult =
          p_afasst_result->sFixedResult;
      if (sFixedResult.sFixedWin.i4W > 0 && sFixedResult.sFixedWin.i4H > 0 &&
          sFixedResult.sFixedWin.i4SubBlkX > 0 &&
          sFixedResult.sFixedWin.i4SubBlkY > 0) {
        struct pd_fixed_roi_result& fixed_roi_res =
            m_pd_res_pkg[j].fixed_roi_res;

        fixed_roi_res.fixed_roi.x = sFixedResult.sFixedWin.i4X;
        fixed_roi_res.fixed_roi.y = sFixedResult.sFixedWin.i4Y;
        fixed_roi_res.fixed_roi.width = sFixedResult.sFixedWin.i4W;
        fixed_roi_res.fixed_roi.height = sFixedResult.sFixedWin.i4H;
        fixed_roi_res.fixed_roi.sub_blk_x = sFixedResult.sFixedWin.i4SubBlkX;
        fixed_roi_res.fixed_roi.sub_blk_y = sFixedResult.sFixedWin.i4SubBlkY;
        memcpy(fixed_roi_res.focus_lens_pos, sFixedResult.i4FocusLensPos,
               sizeof(int32_t) * 512);
        memcpy(fixed_roi_res.conf_lv, sFixedResult.i4ConfidenceLevel,
               sizeof(int32_t) * 512);
        memcpy(fixed_roi_res.pd_value, sFixedResult.fPdValue,
               sizeof(float) * 512);
      }

      /* check PD result is valid or not */
      m_pd_res_pkg[j].updated =
          ((m_pd_res_pkg[j].algo_type & 0xFF) == 0xFF) ? MFALSE : MTRUE;
    }
  }
  pAnalysisData->auto_test_error = m_auto_test_error;

  ret = S_3A_OK;

  return 0;
}

int32_t AfAssistFlow::GetResult(struct af_assist_output_result* result_data) {
  int32_t ret = 0;

  if (result_data) {
    std::lock_guard<std::mutex> autoLock(m_lock);
    memcpy(result_data->pd_res_pkg, m_pd_res_pkg,
           sizeof(struct pd_result_package) * AF_ASSIST_TYPE_NUM);

    if (m_pAFAssistAlgo) {
      int ret = 0;

      memset(&(result_data->exif_debug_info), 0, sizeof(AF_DEBUG_INFO_T));

      NS3A::IAfAssist::ParamUnit units[] = {
          {0, &(result_data->exif_debug_info), sizeof(AF_DEBUG_INFO_T)},
          {1, &(ret), sizeof(int)},
          {2, &(result_data->exif_debug_data.dbg_data[0]),
           sizeof(uint8_t) * STRING_DEBUG_INFO_SIZE},
      };
      NS3A::IAfAssist::ParamGroup group = {sizeof(units) / sizeof(*units),
                                           &units[0]};
      m_pAFAssistAlgo->Process(NS3A::IAfAssist::GET_DEBUG_INFO, &group,
                               sizeof(group));
    }

    ret = 1;
  }

  return ret;
}

int32_t AfAssistFlow::Stop() {
  if (m_pAFAssistAlgo) {
    m_pAFAssistAlgo->Process(NS3A::IAfAssist::AF_ASSIST_UNINIT, nullptr, 0);
    m_pAFAssistAlgo->destroyInstance();
    m_pAFAssistAlgo = nullptr;
  }

  if (m_pAfAsstBufMgr) {
    m_pAfAsstBufMgr->destroyInstance();
    m_pAfAsstBufMgr = nullptr;
  }

  for (uint32_t i = 0; i < 4; i++) {
    if (m_pd_buf_ptr[i]) {
      delete[] m_pd_buf_ptr[i];
      m_pd_buf_ptr[i] = nullptr;
    }
  }

  return 0;
}
