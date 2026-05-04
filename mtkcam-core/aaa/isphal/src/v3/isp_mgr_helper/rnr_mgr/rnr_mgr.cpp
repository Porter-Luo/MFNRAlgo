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
#define LOG_TAG "rnr_mgr"

#ifndef ENABLE_MY_LOG
#define ENABLE_MY_LOG (1)
#endif

#include <BasicModule/auto/isp/isp_db_Type.h>
#include <rnr_mgr/rnr_mgr.h>

// utils
#include <Log_util.h>
#include <aaa_types.h>
#include <isphal/utils/InstanceTemplate.h>
#include <isphalimp/utils/ExifSwTag.h>
#include <isphalimp/utils/Log.h>  // MTKISPHAL_LOG

// custom
#include <camera_custom_nvram.h>
#include <isp_tuning.h>
#include <isp_tuning_custom.h>

#include <array>
#include <memory>
#include <unordered_map>
#include <utility>

// using namespace NSIspTuning;
#define MY_INST std::weak_ptr<RnrMgr>
typedef std::pair<size_t, uint64_t> myIns;
struct my_hash {
  std::size_t operator()(const myIns& ins) const {
    return ins.first ^ ins.second;
  }
};
static std::unordered_map<myIns, MY_INST, my_hash> gMultitonRnrMgr;
static std::mutex g_multiton_lock;

namespace NSIspTuning {

std::shared_ptr<RnrMgr> RnrMgr::createInstance(uint32_t const sensor_idx,
                                               uint64_t const user_id) {
  std::lock_guard<std::mutex> lock(g_multiton_lock);

  std::shared_ptr<RnrMgr> rSingleton =
      gMultitonRnrMgr[std::make_pair(sensor_idx, user_id)].lock();

  if (rSingleton.get() == nullptr) {
    rSingleton = std::make_shared<RnrMgr>(sensor_idx, user_id);

    gMultitonRnrMgr[std::make_pair(sensor_idx, user_id)] = rSingleton;

    HAL_LLD0("allocate instance for idx %d, user id %llu, addr (%p)",
             sensor_idx, user_id, rSingleton.get());
  }

  return rSingleton;
}

std::shared_ptr<RnrMgr> RnrMgr::getInstance(uint32_t const sensor_idx,
                                            uint64_t const user_id) {
  std::lock_guard<std::mutex> lock(g_multiton_lock);

  std::shared_ptr<RnrMgr> rSingleton =
      gMultitonRnrMgr[std::make_pair(sensor_idx, user_id)].lock();

  if (rSingleton.get() != nullptr) {
    return rSingleton;
  } else {
    HAL_LLE0("You must create instance before get !!! (%d, %lu)", sensor_idx,
             user_id);

    return nullptr;
  }
}

#define SET_RNR_EXP_INFO(RNR_EXP, AE_EXP)                                      \
  if (rAEInfo.exp_table.table[AE_EXP_MODE_##AE_EXP##_T].mode > 0) {            \
    input.AEInfo.FW_RNR_AE_##RNR_EXP##_SHUTTER =                               \
        rAEInfo.exp_table.table[AE_EXP_MODE_##AE_EXP##_T].exposure_ns;         \
    input.AEInfo.FW_RNR_AE_##RNR_EXP##_SENSOR_GAIN =                           \
        rAEInfo.exp_table.table[AE_EXP_MODE_##AE_EXP##_T].afe_gain;            \
  } else {                                                                     \
    HAL_LLSUE1("RNR Error: FUS_NUM(%d), but AE_EXP Info " #AE_EXP " Unvalid",  \
               ctrl->base->hwhdr_info.i4fus_num);                              \
  }                                                                            \
  if (rAEInfo.calc_table.table[AE_EXP_MODE_##AE_EXP##_T].mode > 0) {           \
    input.AEInfo.FW_RNR_AE_##RNR_EXP##_CG_GAIN =                               \
        rAEInfo.calc_table.table[AE_EXP_MODE_##AE_EXP##_T].dcg_gain == 0       \
            ? 1024                                                             \
            : rAEInfo.calc_table.table[AE_EXP_MODE_##AE_EXP##_T].dcg_gain;     \
  } else {                                                                     \
    input.AEInfo.FW_RNR_AE_##RNR_EXP##_CG_GAIN = 1024;                         \
    HAL_LLSUE1("RNR Error: FUS_NUM(%d), but AE_CALC Info " #AE_EXP " Unvalid", \
               ctrl->base->hwhdr_info.i4fus_num);                              \
  }

RnrMgr::~RnrMgr() {
  HAL_LLSD0("destroyInstance m_pMTKRNRCamsys(%p), m_pMTKRNRCamsysRepro(%p), "
            "m_pMTKRNRImgsys(%p)", m_pMTKRNRCamsys.get(),
            m_pMTKRNRCamsysRepro.get(), m_pMTKRNRImgsys.get());

  m_pMTKRNRCamsys = nullptr;
  m_pMTKRNRCamsysRepro = nullptr;
  m_pMTKRNRImgsys = nullptr;
}

void RnrMgr::fwAlgocalculateRNRCamSys(mtk::isphal::v1_0::IspBlockControl* ctrl,
                                      isp_fwrnr_Param& swrnr,
                                      void* hwrnr,
                                      size_t groupIdx) {
  RNR_INPUT_STRUCT input = {};
  input.mode = (ctrl->base->mock_camsys)
                   ? 2
                   : (ctrl->base->hwhdr_info.u4support_exp_num <= 1) ? 0 : 1;
  input.sensorFeatureMode = ctrl->base->rMapping_Info.eSensorFeature;
  input.frame_num = (ctrl->base->hwhdr_info.i4fus_num <= 1)
                        ? 1
                        : ctrl->base->hwhdr_info.i4fus_num;
  mtk::isphal::v1_0::IspBlockControl::VHDR_SETTING& instance_info =
      ctrl->vhdr_instance_info[groupIdx];
  if (ctrl->base->hwhdr_info.i4fus_num <= 2) {
    if (instance_info.operator_info.exp_mode == EExposure_T::EExposure_NE) {
      input.target_frame_id = 0;
    } else if (instance_info.operator_info.exp_mode ==
               EExposure_T::EExposure_SE) {
      input.target_frame_id = 1;
    }
  } else if (ctrl->base->hwhdr_info.i4fus_num == 3) {
    if (instance_info.operator_info.exp_mode == EExposure_T::EExposure_NE) {
      input.target_frame_id = 0;
    } else if (instance_info.operator_info.exp_mode ==
               EExposure_T::EExposure_ME) {
      input.target_frame_id = 1;
    } else if (instance_info.operator_info.exp_mode ==
               EExposure_T::EExposure_SE) {
      input.target_frame_id = 2;
    }
  }

  input.bit_depth[input.target_frame_id] =
      ctrl->vhdr_instance_info[groupIdx].operator_info.operator_bit;
  input.AEInfo.FW_RNR_AE_EXP_NUM = input.frame_num;
  ae_isp_info_t& rAEInfo = ctrl->base->ae_info;
  if (ctrl->base->hwhdr_info.i4fus_num <= 1) {
    SET_RNR_EXP_INFO(E0, NE);
  } else if (ctrl->base->hwhdr_info.i4fus_num == 2) {
    SET_RNR_EXP_INFO(E0, NE);
    SET_RNR_EXP_INFO(E1, SE);
    input.AEInfo.FW_RNR_AE_RATIO_E0_E1 = rAEInfo.calc_table.full_ratio;
  } else if (ctrl->base->hwhdr_info.i4fus_num == 3) {
    SET_RNR_EXP_INFO(E0, NE);
    SET_RNR_EXP_INFO(E1, ME);
    SET_RNR_EXP_INFO(E2, SE);
    input.AEInfo.FW_RNR_AE_RATIO_E0_E2 = rAEInfo.calc_table.full_ratio;
    if (rAEInfo.calc_table.table[AE_EXP_MODE_NE_T].mode > 0) {
      input.AEInfo.FW_RNR_AE_RATIO_E0_E1 =
          rAEInfo.calc_table.table[AE_EXP_MODE_NE_T].ratio;
    } else {
      HAL_LLSUE1("RNR Error: FUS_NUM(%d), but AE_CALC Info NE Unvalid",
                 ctrl->base->hwhdr_info.i4fus_num);
    }
    if (rAEInfo.calc_table.table[AE_EXP_MODE_NE_T].mode > 0) {
      input.AEInfo.FW_RNR_AE_RATIO_E1_E2 =
          rAEInfo.calc_table.table[AE_EXP_MODE_ME_T].ratio;
    } else {
      HAL_LLSUE1("RNR Error: FUS_NUM(%d), but AE_CALC Info ME Unvalid",
                 ctrl->base->hwhdr_info.i4fus_num);
    }
  }
  input.RNRInfo = swrnr;
  void* p_exif = ctrl->base->RgbwModeInfo.fgWpath
                     ? reinterpret_cast<void*>(GET_SW_TAG_POINTER(
                           RNR, sizeof(rnr_exif_info), ctrl->pIspSwTagsWpath))
                     : reinterpret_cast<void*>(GET_SW_TAG_POINTER(
                           RNR, sizeof(rnr_exif_info), ctrl->pIspSwTags));
  printInfo(input);
  if (ctrl->base->is_camsys_reprocess) {
    m_pMTKRNRCamsysRepro->RNR_SetParam(RNR_FEATURE_SET_RNR_INFO,
                                  reinterpret_cast<void*>(&input));
    m_pMTKRNRCamsysRepro->RNR_SetParam(RNR_FEATURE_SET_RNR_EXIF_INFO_PTR,
                                       p_exif);
    m_pMTKRNRCamsysRepro->RNR_Main(
        hwrnr, ctrl->vhdr_instance_info[groupIdx].rnrNoiseRatioEst, 0);
  } else {
    m_pMTKRNRCamsys->RNR_SetParam(RNR_FEATURE_SET_RNR_INFO,
                                  reinterpret_cast<void*>(&input));
    m_pMTKRNRCamsys->RNR_SetParam(RNR_FEATURE_SET_RNR_EXIF_INFO_PTR,
                                  p_exif);
    m_pMTKRNRCamsys->RNR_Main(
        hwrnr, ctrl->vhdr_instance_info[groupIdx].rnrNoiseRatioEst, 0);
  }
  if (p_exif) {
    reinterpret_cast<rnr_exif_info*>(p_exif)->
      FW_RNR_NR_TUNING.FW_RNR_ER_MAPPING = ctrl->er_mapping;
  }
  HAL_LLSUD2_IF(m_logen, "RNR output noise ratio est groupIdx(%lu), value(%d)",
                groupIdx, ctrl->vhdr_instance_info[groupIdx].rnrNoiseRatioEst);
}

void RnrMgr::fwAlgocalculateRNRImgSys(mtk::isphal::v1_0::IspBlockControl* ctrl,
                                      isp_fwrnr_Param& swrnr,
                                      void* hwrnr) {
  RNR_INPUT_STRUCT input = {};
  input.mode = (ctrl->base_imgsys->mock_imgsys) ? 2 : 0;
  input.bit_depth[0] = ctrl->vhdr_instance_info[3].operator_info.operator_bit;
  input.frame_num = 1;
  ae_isp_info_t& rAEInfo = ctrl->base->ae_info;
  input.AEInfo.FW_RNR_AE_EXP_NUM = 1;
  SET_RNR_EXP_INFO(E0, NE);
  input.RNRInfo = swrnr;
  void* p_exif = reinterpret_cast<void*>(
      GET_SW_TAG_POINTER(RNR, sizeof(rnr_exif_info), ctrl->pIspSwTags));

  printInfo(input);
  m_pMTKRNRImgsys->RNR_SetParam(RNR_FEATURE_SET_RNR_INFO,
                                reinterpret_cast<void*>(&input));
  m_pMTKRNRImgsys->RNR_SetParam(RNR_FEATURE_SET_RNR_EXIF_INFO_PTR, p_exif);
  m_pMTKRNRImgsys->RNR_Main(hwrnr, ctrl->vhdr_instance_info[3].rnrNoiseRatioEst,
                            1);
  HAL_LLSUD2_IF(m_logen, "RNR output noise ratio est(%d)",
                ctrl->vhdr_instance_info[3].rnrNoiseRatioEst);
}

void RnrMgr::printInfo(const RNR_INPUT_STRUCT& input) const {
  HAL_LLSUD2_IF(
      m_logen,
      "RNR input info: mode(%d), sensorFeatureMode(%d), frame_num(%d), "
      "target_frame_id(%d), bit_depth(%d, %d, %d), tuning param(%p)",
      input.mode, input.sensorFeatureMode, input.frame_num,
      input.target_frame_id, input.bit_depth[0], input.bit_depth[1],
      input.bit_depth[2], &(input.RNRInfo));
  const RNR_INPUT_AE_INFO_T& rnrAeInfo = input.AEInfo;
  HAL_LLSUD2_IF(
      m_logen,
      "RNR AE info: EXP_NUM(%u), SHUTTER_E0~3(%lu, %lu, %lu, %lu), "
      "SENSOR_GAIN_E0~3(%u, %u, %u, %u), CG_GAIN_E0~3(%u, %u, %u, %u), "
      "RATIO_E0_E1~3(%u, %u, %u), RATIO_E1~E3(%u, %u), RATIO_E2_E3(%u)",
      rnrAeInfo.FW_RNR_AE_EXP_NUM, rnrAeInfo.FW_RNR_AE_E0_SHUTTER,
      rnrAeInfo.FW_RNR_AE_E1_SHUTTER, rnrAeInfo.FW_RNR_AE_E2_SHUTTER,
      rnrAeInfo.FW_RNR_AE_E3_SHUTTER, rnrAeInfo.FW_RNR_AE_E0_SENSOR_GAIN,
      rnrAeInfo.FW_RNR_AE_E1_SENSOR_GAIN, rnrAeInfo.FW_RNR_AE_E2_SENSOR_GAIN,
      rnrAeInfo.FW_RNR_AE_E3_SENSOR_GAIN, rnrAeInfo.FW_RNR_AE_E0_CG_GAIN,
      rnrAeInfo.FW_RNR_AE_E1_CG_GAIN, rnrAeInfo.FW_RNR_AE_E2_CG_GAIN,
      rnrAeInfo.FW_RNR_AE_E3_CG_GAIN, rnrAeInfo.FW_RNR_AE_RATIO_E0_E1,
      rnrAeInfo.FW_RNR_AE_RATIO_E0_E2, rnrAeInfo.FW_RNR_AE_RATIO_E0_E3,
      rnrAeInfo.FW_RNR_AE_RATIO_E1_E2, rnrAeInfo.FW_RNR_AE_RATIO_E1_E3,
      rnrAeInfo.FW_RNR_AE_RATIO_E2_E3);
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
};  // namespace NSIspTuning
