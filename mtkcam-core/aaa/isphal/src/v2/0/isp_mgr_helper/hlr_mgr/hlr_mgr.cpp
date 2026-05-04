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
#define LOG_TAG "hlr_mgr"

#include <hlr_mgr/hlr_mgr.h>

// utils
#include <isphal/utils/InstanceTemplate.h>  // mtk::isphal::INST_T
#include <isphalimp/utils/Log.h>            // MTKISPHAL_LOG
#include <isphalimp/utils/Properties.h>     // mtk::isphal::GET_PROP
#include <isphalimp/utils/ExifSwTag.h>      // mtk::isphal::setExifSwTag
#include <algo_aosp_util.h>  // algo aosp utils

#include <unordered_map>
#include <memory>
#include <utility>

#include "mtkcam-impl/utils/std/TracePlatform.h"  // CAM_TRACE_NAME

#define MY_INST std::weak_ptr<HlrMgr>
typedef std::pair<size_t, uint64_t> myIns;
struct my_hash {
  std::size_t operator()(const myIns& ins) const {
    return ins.first ^ ins.second;
  }
};
static std::unordered_map<myIns, MY_INST, my_hash> gMultitonHlrMgr;
static std::mutex g_multiton_lock;

namespace NSIspTuning {

std::shared_ptr<HlrMgr>
HlrMgr::createInstance(uint32_t const sensor_idx,
                               uint64_t const user_id) {
  std::lock_guard<std::mutex> lock(g_multiton_lock);

  if (sensor_idx >= SENSOR_IDX_MAX) {
    MTKISPHAL_LOGE("[%s] Unsupport sensor Index: %u\n", __FUNCTION__,
                   sensor_idx);
    return nullptr;
  }

  std::shared_ptr<HlrMgr> rSingleton =
  gMultitonHlrMgr[std::make_pair(sensor_idx, user_id)].lock();

  if (rSingleton.get() == nullptr) {
    rSingleton = std::make_shared<HlrMgr>(sensor_idx, user_id);

    gMultitonHlrMgr[std::make_pair(sensor_idx, user_id)] = rSingleton;

    MTKISPHAL_LOGD(
        "[%s] allocate instance for idx %u, "
        "user id %llu, addr (%p)",
        __FUNCTION__, sensor_idx, user_id, rSingleton.get());
  }

  return rSingleton;
}

std::shared_ptr<HlrMgr>
HlrMgr::getInstance(uint32_t const sensor_idx, uint64_t const user_id) {
  std::lock_guard<std::mutex> lock(g_multiton_lock);

  std::shared_ptr<HlrMgr> rSingleton =
    gMultitonHlrMgr[std::make_pair(sensor_idx, user_id)].lock();

  if (rSingleton.get() != nullptr) {
    return rSingleton;
  } else {
    MTKISPHAL_LOGE("[%s] You must create instance before get !!! (%u, %llu)\n",
                   __FUNCTION__, sensor_idx, user_id);

    return nullptr;
  }
}

HlrMgr::HlrMgr(uint32_t const sensor_idx, uint64_t const user_id)
    : m_sensor_idx(sensor_idx), m_user_id(user_id), m_debug_log(0) {
  m_debug_log = mtk::isphal::GET_PROP("vendor.debug.isp.hlr_mgr.log", 0);

  // Algo AOSP Decoupling Pointer
  memset(&m_toneDB_init, 0, sizeof(m_toneDB_init));
  m_toneDB_init.func_set.print = &algo_log_print;
  m_toneDB_init.func_set.get_prop = &GET_PROP_AOSP;
  m_toneDB_init.func_set.set_prop = &SET_PROP_AOSP;
  m_toneDB_init.user_id = m_user_id;
  m_toneDB_init.query_module = DB_QUERY_HLR;

  toneutil_init(m_sensor_idx, &m_toneDB_init, sizeof(m_toneDB_init));

  MTKISPHAL_LOGD("[%s] allocate instance for idx %u, user id 0x%llx",
                 __FUNCTION__, m_sensor_idx, m_user_id);
}

HlrMgr::~HlrMgr() {
  toneutil_db_mapping_key tone_db_map_key = {0};
  tone_db_map_key.user_id                 = m_user_id;
  tone_db_map_key.query_module            = DB_QUERY_HLR;
  toneutil_db_delete(m_sensor_idx, &tone_db_map_key, sizeof(tone_db_map_key));
  MTKISPHAL_LOGD("[%s] destory instance for idx %u, user id 0x%llx",
                 __FUNCTION__, m_sensor_idx, m_user_id);
}

int32_t HlrMgr::fwAlgoCalculateHLR(mtk::isphal::v1_0::IspBlockControl* pCtrl,
                                   hlr_output_t& pHLRout,
                                   bool isImgSys) {
  CAM_TRACE_NAME("fwAlgoCalculateHLR");

  // mapping key
  CAM_IDX_QRY_COMB_ISP7* rMapping_Info = nullptr;
  if (isImgSys) {
    rMapping_Info = &pCtrl->base_imgsys->rMapping_Info;
  } else {
    rMapping_Info = &pCtrl->base->rMapping_Info;
  }

  // AI TAG
  hlr_mode_enum_input eHDR_Mode = HLR_INPUT_MODE_OFF;
  if (pCtrl->base->ae_info.isp_data.rAETargetMode == 1) {
    eHDR_Mode = HLR_INPUT_MODE_MVHDR;
  }

  // AI TAG
  hlr_ai_tag_enum_input AiTag = HLR_INPUT_AI_TAG_DEFAULT;
  if (pCtrl->base_imgsys->hlr_info.hlr_p2_fake_ratio != 0) {
    AiTag = HLR_INPUT_AI_TAG_0;  // AI-HDR
  }

  // Customize Bit
  hlr_cust_tag_enum_input customer_bit_tag = HLR_INPUT_CUST_TAG_OFF;
  int32_t cus_bit = pCtrl->bit_info.hlr_bit;
  if (pCtrl->bit_info.enable && (cus_bit != 12)) {
    customer_bit_tag = HLR_INPUT_CUST_TAG_ON;
  }

  // OBC OFST
  hlr_obc_offset_tag_enum_input eOBC_offset_tag = HLR_INPUT_OBC_OFFSET_OFF;
  if (pCtrl->base->hwhdr_info.i4fus_num > 1) {
    eOBC_offset_tag = HLR_INPUT_OBC_OFFSET_ON;
  }
  int32_t obc_base = 0;  // 0: R1, 1: R2, 2: R3
  switch (rMapping_Info->eSensorFeature) {
    case ESensorFeature_ms_2exp_se_ne:
    case ESensorFeature_dcg_3exp_dcg12_sge:
    case ESensorFeature_dcg_3exp_dcg14_sge:
    case ESensorFeature_qdol4_3exp_mqd12_se:
    case ESensorFeature_qdol4_3exp_mqd14_se:
      // use obc_r2
      obc_base = 1;
      break;
    default:
      // use obc_r1
      obc_base = 0;
      break;
  }
  int32_t max_obc_ofst = pCtrl->hwblock_obc_info[obc_base].ofst.max_ofst;

  // Sensor Feature
  hlr_sensor_feature_tag_enum_input eSenFeature_tag = HLR_INPUT_SF_DEFAULT_TAG;
  switch (rMapping_Info->eSensorFeature) {
    case ESensorFeature_dcg_2exp_dcg14:
      eSenFeature_tag = HLR_INPUT_SF_DCG_2EXP_DCG14_TAG;
      break;
    case ESensorFeature_dcg_3exp_sge_dcg14:
      eSenFeature_tag = HLR_INPUT_SF_DCG_3EXP_SGE_DCG14_TAG;
      break;
    case ESensorFeature_qdol4_4exp_mqd14_mqd14:
      eSenFeature_tag = HLR_INPUT_SF_QDOL4_4EXP_MQD14_MQD14_TAG;
      break;
    case ESensorFeature_qdol4_3exp_ne_mqd14:
      eSenFeature_tag = HLR_INPUT_SF_QDOL4_3EXP_NE_MQD14_TAG;
      break;
    case ESensorFeature_fc_2exp_mqd14:
      eSenFeature_tag = HLR_INPUT_SF_FC_2EXP_MQD14_TAG;
      break;
    case ESensorFeature_dcg_2exp_dcg12:
      eSenFeature_tag = HLR_INPUT_SF_DCG_2EXP_DCG12_TAG;
      break;
    case ESensorFeature_dcg_3exp_sge_dcg12:
      eSenFeature_tag = HLR_INPUT_SF_DCG_3EXP_SGE_DCG12_TAG;
      break;
    case ESensorFeature_qdol4_4exp_mqd12_mqd12:
      eSenFeature_tag = HLR_INPUT_SF_QDOL4_4EXP_MQD12_MQD12_TAG;
      break;
    case ESensorFeature_qdol4_3exp_ne_mqd12:
      eSenFeature_tag = HLR_INPUT_SF_QDOL4_3EXP_NE_MQD12_TAG;
      break;
    case ESensorFeature_fc_2exp_mqd12:
      eSenFeature_tag = HLR_INPUT_SF_FC_2EXP_MQD12_TAG;
      break;
    default:
      eSenFeature_tag = HLR_INPUT_SF_DEFAULT_TAG;
      break;
  }

  // Mock Mode
  hlr_mock_tag_enum_input mock_mode_tag = HLR_INPUT_MOCK_TAG_OFF;
  if ((!isImgSys && pCtrl->base->mock_camsys) ||
      (isImgSys && pCtrl->base_imgsys->mock_imgsys)) {
    mock_mode_tag = HLR_INPUT_MOCK_TAG_ON;
  }

  // Tone DB
  toneutil_db_mapping_key tone_db_map_key;
  tone_db_map_key.action        = rMapping_Info->eAction;
  tone_db_map_key.app           = rMapping_Info->eApp;
  tone_db_map_key.cameraModule  = rMapping_Info->eCameraModule;
  tone_db_map_key.custom        = rMapping_Info->eCustom;
  tone_db_map_key.customFeature = rMapping_Info->eCustomFeature;
  tone_db_map_key.feature       = rMapping_Info->eFeature;
  tone_db_map_key.flash         = rMapping_Info->eFlash;
  tone_db_map_key.project       = rMapping_Info->eProject;
  tone_db_map_key.sensorFeature = rMapping_Info->eSensorFeature;
  tone_db_map_key.sensorMode    = rMapping_Info->eSensorMode;
  tone_db_map_key.YUVSize       = rMapping_Info->eYUVSize;
  tone_db_map_key.zoom          = rMapping_Info->eZoom;
  tone_db_map_key.stage         = rMapping_Info->eStage;
  tone_db_map_key.flashDevice   = 0;
  tone_db_map_key.sensor        = pCtrl->base->i4_sensor_id;
  tone_db_map_key.user_id       = m_user_id;
  tone_db_map_key.query_module  = DB_QUERY_HLR;
  void* p_db = nullptr;
  {
    CAM_TRACE_NAME("toneutil_db_query");
    p_db = toneutil_db_query(m_sensor_idx,
                             &tone_db_map_key,
                             sizeof(tone_db_map_key),
                             DB_QUERY_HLR);
  }
  if (p_db == nullptr) {
    MTKISPHAL_LOGE("[%s] Tone DB util return nullptr: %p", __FUNCTION__, p_db);
    return -1;
  }

  hlr_input_t tmpAlgoIn = {
      pCtrl->base->ae_info.isp_data.i4RealLightValue_x10,
      pCtrl->base->awb_info.cct,
      isImgSys ?
        100 :                                               // Imgsys no FUS
        (pCtrl->base->ae_info.calc_table.full_ratio / 10),  // base 1000 to 100
      pCtrl->base_imgsys->hlr_info.hlr_p2_fake_ratio,     // AIHDR Ratio
      cus_bit,                                            // default is 12
      max_obc_ofst,                                     // obc_offset_gr
      pCtrl->base->ae_info.exp_table.table[AE_EXP_MODE_NE_T].isp_gain,  // GR
      pCtrl->base->ae_info.exp_table.table[AE_EXP_MODE_NE_T].isp_gain,  // GB
      pCtrl->base->ae_info.exp_table.table[AE_EXP_MODE_NE_T].isp_gain,  // R
      pCtrl->base->ae_info.exp_table.table[AE_EXP_MODE_NE_T].isp_gain,  // B
      eHDR_Mode,
      AiTag,             // AI TAG
      customer_bit_tag,  // cust_tag
      eOBC_offset_tag,   // obc_offset_tag
      reinterpret_cast<const hlr_nvram*>(p_db),
      NULL,  // func
      mock_mode_tag,  // mock
      eSenFeature_tag
  };
  tmpAlgoIn.func.print = &hlr_log_print;

  void* p_exif =
    GET_SW_TAG_POINTER(HLR, sizeof(hlr_exif_info_t), pCtrl->pIspSwTags);

  pHLRout.phlr_debug_info = reinterpret_cast<hlr_exif_info_t*>(p_exif);

  MTKISPHAL_LOGD_IF(m_debug_log,
    "[%s][ALG IN] lv_input(%d) cct_input(%d) hdr_ratio(%d) aihdr_ratio(%d)"
    " dgn_gr(%d) dgn_gb(%d) dgn_r(%d) dgn_b(%d) hlr_mode(%d) ai_tag(%d)"
    " cust_bit(%d) cust_tag(%d) obc_offset_gr(%d) obc_offset_tag(%d)"
    " p_hlr_nvram(%p) mock_tag(%d)",
    __FUNCTION__,
    tmpAlgoIn.lv_input,
    tmpAlgoIn.cct_input,
    tmpAlgoIn.hdr_ratio,
    tmpAlgoIn.aihdr_ratio,
    tmpAlgoIn.dgn_gr,
    tmpAlgoIn.dgn_gb,
    tmpAlgoIn.dgn_r,
    tmpAlgoIn.dgn_b,
    tmpAlgoIn.hlr_mode,
    tmpAlgoIn.ai_tag,
    tmpAlgoIn.cust_bit,
    tmpAlgoIn.cust_tag,
    tmpAlgoIn.obc_offset_gr,
    tmpAlgoIn.obc_offset_tag,
    tmpAlgoIn.p_hlr_nvram,
    tmpAlgoIn.mock_tag);

  {
    CAM_TRACE_NAME("hlr_main");
    hlr_main(&tmpAlgoIn, &pHLRout);
  }

  MTKISPHAL_LOGD_IF(m_debug_log,
    "[%s][ALG OUT] est_y0(0x%08x) est_y1(0x%08x) est_y2(0x%08x) est_y3(0x%08x)"
    " est_x0(0x%08x) est_x1(0x%08x) est_x2(0x%08x) est_x3(0x%08x)"
    " est_s0(0x%08x) est_s1(0x%08x) est_s2(0x%08x) lmg(0x%08x) prt(0x%08x)"
    " clp(0x%08x) efct(0x%08x) est_dyn(0x%08x) link(0x%08x)",
    __FUNCTION__,
    pHLRout.hlr_out_hw_setting.hlr_est_y0,
    pHLRout.hlr_out_hw_setting.hlr_est_y1,
    pHLRout.hlr_out_hw_setting.hlr_est_y2,
    pHLRout.hlr_out_hw_setting.hlr_est_y3,
    pHLRout.hlr_out_hw_setting.hlr_est_x0,
    pHLRout.hlr_out_hw_setting.hlr_est_x1,
    pHLRout.hlr_out_hw_setting.hlr_est_x2,
    pHLRout.hlr_out_hw_setting.hlr_est_x3,
    pHLRout.hlr_out_hw_setting.hlr_est_s0,
    pHLRout.hlr_out_hw_setting.hlr_est_s1,
    pHLRout.hlr_out_hw_setting.hlr_est_s2,
    pHLRout.hlr_out_hw_setting.hlr_est_lmg,
    pHLRout.hlr_out_hw_setting.hlr_est_prt,
    pHLRout.hlr_out_hw_setting.hlr_est_clp,
    pHLRout.hlr_out_hw_setting.hlr_est_efct,
    pHLRout.hlr_out_hw_setting.hlr_est_est_dyn,
    pHLRout.hlr_out_hw_setting.hlr_est_link);
  return 0;
}
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
};  // namespace NSIspTuning
