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
#define LOG_TAG "ai_color_mgr"

#ifndef ENABLE_MY_LOG
#define ENABLE_MY_LOG (1)
#endif

#include <BasicModule/auto/isp/isp_db_Type.h>
#include <ai_color_mgr/ai_color_mgr.h>
#include <fw_aicolor/fw_aicolor.h>
#include <fw_aics/fw_aics.h>
#include <tuning/TuningDataProviderAuxStruct.h>

// utils
#include <aaa_types.h>
#include <isphal/utils/InstanceTemplate.h>
#include <isphalimp/utils/Properties.h>     // mtk::isphal::GET_PROP
#include <isphalimp/utils/ExifSwTag.h>
#include <isphalimp/utils/Log.h>  // MTKISPHAL_LOG
#include <Log_util.h>
#include <mtkcam-interfaces/utils/ndd/INdd.h>
#include <mtkcam-interfaces/utils/odt/IOnDeviceTuning.h>
#include <mtkcam-interfaces/utils/cat/CamAutoTestLogger.h>

// custom
#include <camera_custom_nvram.h>
#include <isp_tuning.h>

#include <array>
#include <memory>
#include <unordered_map>
#include <utility>

#define MY_INST std::weak_ptr<AiColorMgr>
typedef std::pair<size_t, uint64_t> myIns;
struct my_hash {
  std::size_t operator()(const myIns& ins) const {
    return ins.first ^ ins.second;
  }
};
static std::unordered_map<myIns, MY_INST, my_hash> gMultitonAiColorMgr;
static std::mutex g_multiton_lock;

namespace NSIspTuning {

std::shared_ptr<AiColorMgr>
AiColorMgr::createInstance(uint32_t const sensor_idx,
                           uint64_t const user_id) {
  std::lock_guard<std::mutex> lock(g_multiton_lock);

  std::shared_ptr<AiColorMgr> rSingleton =
  gMultitonAiColorMgr[std::make_pair(sensor_idx, user_id)].lock();

  if (rSingleton.get() == nullptr) {
    rSingleton = std::make_shared<AiColorMgr>(sensor_idx, user_id);

    gMultitonAiColorMgr[std::make_pair(sensor_idx, user_id)] = rSingleton;

    HAL_LLD0("allocate instance for idx %d, user id %lu, addr (%p)",
             sensor_idx, user_id, rSingleton.get());
  }

  return rSingleton;
}

std::shared_ptr<AiColorMgr>
AiColorMgr::getInstance(uint32_t const sensor_idx, uint64_t const user_id) {
  std::lock_guard<std::mutex> lock(g_multiton_lock);

  std::shared_ptr<AiColorMgr> rSingleton =
    gMultitonAiColorMgr[std::make_pair(sensor_idx, user_id)].lock();

  if (rSingleton.get() != nullptr) {
    return rSingleton;
  } else {
    HAL_LLE0("You must create instance before get !!! (%d, %lu)",
             sensor_idx, user_id);

    return nullptr;
  }
}

AiColorMgr::AiColorMgr(uint32_t const sensor_idx, uint64_t const user_id)
    : m_sensor_index(sensor_idx)
    , m_user_id(user_id)
    , m_fwaicsEnable(1)
    , m_fwaicolorEnable(1)
    , m_csmsRegHistory {}
    , m_vcsmsRegHistory {}
    , m_vaicolorYhsHistory {}
    , m_vaicolorConfHistory {}
    , m_vaicolorTgtOfstHistory {}
#if EN_CSMCS_D1
    , m_csmcsRegHistory {}
    , m_vcsmcsRegHistory {}
    , m_aicsWeightHistory {}
    , m_vaicsWeightHistory {}
    , m_aicsFDHistory {}
    , m_vaicsFDHistory {}
#endif
    , m_isAicsFirstTime(true)
    , m_isAicolorFirstTime(true) {
  m_debug_log = mtk::isphal::GET_PROP("vendor.debug.ai_color.log", 0);
  m_useAisegTestData =
    mtk::isphal::GET_PROP("vendor.debug.ai_color.test_data", 0);
  m_fwaicsEnable = mtk::isphal::GET_PROP("vendor.debug.fw_aics.enable", 1);
  m_fwaicolorEnable =
    mtk::isphal::GET_PROP("vendor.debug.fw_aicolor.enable", 1);
  HAL_LLD2_IF(m_debug_log, "adb: m_debug_log(%d), m_useAisegTestData(%d), "
    "m_fwaicsEnable(%d), m_fwaicolorEnable(%d)",
    m_debug_log, m_useAisegTestData, m_fwaicsEnable, m_fwaicolorEnable);
}

#if EN_CSMCS_D1
void AiColorMgr::fwAlgocalculateVAICS(mtk::isphal::v1_0::IspBlockControl* ctrl,
                                      CSMCS_DB_PARAM_T& db_data,
                                      mtk_img_uapi_regmap_raw_csmcs* p_regs) {
  const bool notTestMode = (m_useAisegTestData == 0);
  const bool noAicolorInfo = (ctrl->in_ai_streaming_info == nullptr);
  if (notTestMode && noAicolorInfo) {
    HAL_LLD2_IF(m_debug_log, "by pass VAICS m_useAisegTestData(%d), "
      "in_ai_streaming_info(%p)",
      m_useAisegTestData, ctrl->in_ai_streaming_info);
    return;
  }
  if (isCsmcsDbNull(db_data)) {
    return;
  }

  AICS_INFO aics_info = queryAicsInfo(ctrl);
  AISEG_INFO aiseg_info = queryAisegInfo(ctrl);
  AICS_ISP_DB_INDEX aics_db_index = queryAicsDbIndex(db_data);

  bool aiAssistedColorFlag = (m_fwaicsEnable == 1);
  mtk::isphal::CAMERA_TUNING_FD_INFO_T fd_info =
    ctrl->base_imgsys->rFdInfo_p2Domain;
  uint32_t RRZ_IN_W = ctrl->base_imgsys->rCropRzInfo.imgsys_in_size.width();
  uint32_t RRZ_IN_H = ctrl->base_imgsys->rCropRzInfo.imgsys_in_size.height();
  AICS_IN_STRUCT aics_in = {
    .AI_ASSISTED_COLOR_FLAG = aiAssistedColorFlag,
    .IS_CAPTURE = ctrl->base_imgsys->is_capture,
    .IS_SIMPLE_CAPTURE = test_NOT_SIMPLE_CAPTURE,
    .UPPER_CT = db_data.UPPER_CT,
    .LOWER_CT = db_data.LOWER_CT,
    .UPPER_LV = db_data.UPPER_LV,
    .LOWER_LV = db_data.LOWER_LV,
    .aiseg_info = aiseg_info,
    .aics_info = aics_info,
    .fd_info = fd_info,
    .RRZ_IN_W = RRZ_IN_W,
    .RRZ_IN_H = RRZ_IN_H,
    .aics_db_index = aics_db_index,
    .db_fwaics_lv_lo_ct_lo = *(db_data.fwaics_Param_LL),
    .db_fwaics_lv_lo_ct_up = *(db_data.fwaics_Param_LU),
    .db_fwaics_lv_up_ct_lo = *(db_data.fwaics_Param_UL),
    .db_fwaics_lv_up_ct_up = *(db_data.fwaics_Param_UU),
    .db_csmcs = *(db_data.csmcs_Param_Current),
    .db_aics_param = *(db_data.aicsparam_Param_Current),
    .db_aicolor_param = *(db_data.aicolorparam_Param_Current),
  };

  void* p_exif =
    GET_SW_TAG_POINTER(AICS, sizeof(AICS_EXIF_INFO), ctrl->pIspSwTags);
  uint8_t* CSMCI = queryCsmci(ctrl);
  AICS_OUT_STRUCT aics_out = {
    .aics_tbl = p_regs,
    .AI_WEIGHT_MAP = CSMCI,
    .exif_info = reinterpret_cast<AICS_EXIF_INFO*>(p_exif),
  };

  std::unique_ptr<uint8_t[]> workingBuffer;
  AICS_INOUT_STRUCT aics_inout = {
    .aics_prv = &m_csmcsRegHistory,
    .vaics_prv = &m_vcsmcsRegHistory,
    .IS_FIRST_TIME = m_isAicsFirstTime,
    .BUFADDR = workingBuffer.get(),
    .WEIGHT = m_vaicsWeightHistory,
    .FINAL_FD_INFO = m_vaicsFDHistory,
  };

  logAicsInput(aics_in);
  FW_AICS_CALCULATE(aics_in, aics_out, aics_inout);
  logVaicsWeight(m_vaicsWeightHistory);
  NDD_AICS(ctrl);
  HAL_LLD2_IF(m_debug_log, "-");
  return;
}

void AiColorMgr::fwAlgocalculateAICS(mtk::isphal::v1_0::IspBlockControl* ctrl,
                                     CSMCS_DB_PARAM_T& db_data,
                                     mtk_img_uapi_regmap_raw_csmcs* p_regs) {
  HAL_LLD2_IF(m_debug_log, "+");

  if (isCsmcsDbNull(db_data)) {
    return;
  }

  AICS_INFO aics_info = queryAicsInfo(ctrl);
  AISEG_INFO aiseg_info = queryAisegInfo(ctrl);
  AICS_ISP_DB_INDEX aics_db_index = queryAicsDbIndex(db_data);

  uint32_t bufferSize = FW_AICS_BUFSIZE_QUERY(aiseg_info);
  aiseg_info.BUF_SIZE = bufferSize;

  bool aiAssistedColorFlag = (m_fwaicsEnable == 1);
  mtk::isphal::CAMERA_TUNING_FD_INFO_T fd_info =
    ctrl->base_imgsys->rFdInfo_p2Domain;
  uint32_t RRZ_IN_W = ctrl->base_imgsys->rCropRzInfo.imgsys_in_size.width();
  uint32_t RRZ_IN_H = ctrl->base_imgsys->rCropRzInfo.imgsys_in_size.height();
  AICS_IN_STRUCT aics_in = {
    .AI_ASSISTED_COLOR_FLAG = aiAssistedColorFlag,
    .IS_CAPTURE = ctrl->base_imgsys->is_capture,
    .IS_SIMPLE_CAPTURE = test_IS_SIMPLE_CAPTURE,
    .UPPER_CT = db_data.UPPER_CT,
    .LOWER_CT = db_data.LOWER_CT,
    .UPPER_LV = db_data.UPPER_LV,
    .LOWER_LV = db_data.LOWER_LV,
    .aiseg_info = aiseg_info,
    .aics_info = aics_info,
    .fd_info = fd_info,
    .RRZ_IN_W = RRZ_IN_W,
    .RRZ_IN_H = RRZ_IN_H,
    .aics_db_index = aics_db_index,
    .db_fwaics_lv_lo_ct_lo = *(db_data.fwaics_Param_LL),
    .db_fwaics_lv_lo_ct_up = *(db_data.fwaics_Param_LU),
    .db_fwaics_lv_up_ct_lo = *(db_data.fwaics_Param_UL),
    .db_fwaics_lv_up_ct_up = *(db_data.fwaics_Param_UU),
    .db_csmcs = *(db_data.csmcs_Param_Current),
    .db_aics_param = *(db_data.aicsparam_Param_Current),
    .db_aicolor_param = *(db_data.aicolorparam_Param_Current),
  };

  void* p_exif =
    GET_SW_TAG_POINTER(AICS, sizeof(AICS_EXIF_INFO), ctrl->pIspSwTags);

  uint8_t* CSMCI = queryCsmci(ctrl);
  AICS_OUT_STRUCT aics_out = {
    .aics_tbl = p_regs,
    .AI_WEIGHT_MAP = CSMCI,
    .exif_info = reinterpret_cast<AICS_EXIF_INFO*>(p_exif),
  };

  std::unique_ptr<uint8_t[]> workingBuffer;
  workingBuffer = std::make_unique<uint8_t[]>(aiseg_info.BUF_SIZE);
  AICS_INOUT_STRUCT aics_inout = {
    .aics_prv = &m_csmcsRegHistory,
    .IS_FIRST_TIME = m_isAicsFirstTime,
    .BUFADDR = workingBuffer.get(),
    .WEIGHT = m_aicsWeightHistory,
    .FINAL_FD_INFO = m_aicsFDHistory,
  };

  CAT_LOGD("[CAT][ISP] AICS_ReqID:%lu AICS_FRAME_ID:%d AICS_NEED_EXIF:%d",
           ctrl->base->u8Id, aics_in.aics_info.FRAME_ID,
           p_exif ? 1 : 0);

  logAicsInput(aics_in);
  FW_AICS_CALCULATE(aics_in, aics_out, aics_inout);
  ODT_AICS(ctrl);
  NDD_AICS(ctrl);
  HAL_LLD2_IF(m_debug_log, "-");
  return;
}
#endif  // EN_CSMCS_D1


void AiColorMgr::fwAlgocalculateAICOLOR(
    mtk::isphal::v1_0::IspBlockControl* ctrl, CSMC_DB_PARAM_T& db_data,
    mtk_img_uapi_regmap_raw_csmc* p_regs) {
  if (isCsmcDbNull(db_data)) {
    return;
  }

  AICOLOR_INFO aicolor_info = {
    .FRAME_ID = static_cast<uint32_t>(ctrl->base->u8Id),
    .RealLV = ctrl->base->ae_info.isp_data.i4RealLightValue_x10,
    .NoPrefCCT = static_cast<uint32_t>(ctrl->base->awb_info.cct),
  };
  mtk::isphal::CAMERA_TUNING_FD_INFO_T fd_info =
    ctrl->base_imgsys->rFdInfo_p2Domain;

  AICOLOR_ISP_DB_INDEX aicolor_db_index = queryAicolorDbIndex(db_data);

  uint32_t* csmcso = queryCsmcso(ctrl);
  bool valid = (csmcso != nullptr);
  if (m_fwaicolorEnable == 0) {
    valid = false;
  }

  AICOLOR_IN_STRUCT aicolor_in = {
    .AI_ASSISTED_COLOR_FLAG = valid,
    .AISEG_FLAG = valid,
    .CSMCSO = csmcso,
    .IS_CAPTURE = ctrl->base_imgsys->is_capture,
    .IS_SIMPLE_CAPTURE = test_NOT_SIMPLE_CAPTURE,
    .UPPER_CT = db_data.UPPER_CT,
    .LOWER_CT = db_data.LOWER_CT,
    .UPPER_LV = db_data.UPPER_LV,
    .LOWER_LV = db_data.LOWER_LV,
    .aicolor_info = aicolor_info,
    .fd_info = fd_info,
    .aicolor_db_index = aicolor_db_index,
    .db_fwaicolor_lv_lo_ct_lo = *(db_data.fwaicolor_Param_LL),
    .db_fwaicolor_lv_lo_ct_up = *(db_data.fwaicolor_Param_LU),
    .db_fwaicolor_lv_up_ct_lo = *(db_data.fwaicolor_Param_UL),
    .db_fwaicolor_lv_up_ct_up = *(db_data.fwaicolor_Param_UU),
    .db_aicolor_param = *(db_data.aicolorparam_Param_Current),
  };

  void* p_exif =
    GET_SW_TAG_POINTER(AICOLOR, sizeof(AICOLOR_EXIF_INFO), ctrl->pIspSwTags);
  AICOLOR_OUT_STRUCT aicolor_out = {
    .aicolor_tbl = p_regs,
    .exif_info = reinterpret_cast<AICOLOR_EXIF_INFO*>(p_exif),
  };

  VAICOLOR_WEI_INFO vaicolor_wei_info = getWeightInfo(ctrl);
  VAICOLOR_FD_INFO vaicolor_fd_info = getFDInfo(ctrl);
  AICOLOR_INOUT_STRUCT aicolor_inout = {
    .aicolor_prv = &m_csmsRegHistory,
    .vaicolor_prv = &m_vcsmsRegHistory,
    .IS_FIRST_TIME = m_isAicolorFirstTime,
    .VAICOLOR_WEIGHT = vaicolor_wei_info,
    .VAICOLOR_CONF = &m_vaicolorConfHistory,
    .info_prv = &m_vaicolorYhsHistory,
    .tgt_ofst_prv = &m_vaicolorTgtOfstHistory,
    .VAICOLOR_FD = vaicolor_fd_info,
  };

  logAiColorInput(aicolor_in);
  FW_AICOLOR_CALCULATE(aicolor_in, aicolor_out, aicolor_inout);
  NDD_AICOLOR(ctrl);
  return;
}

//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
};  // namespace NSIspTuning
