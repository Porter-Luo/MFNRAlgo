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
#define LOG_TAG "isplsc_mgr"

#include <isplsc_mgr/isplsc_mgr.h>
#include <isplsc_mgr/isplsc_mgr_custom.h>

// utils
#include <aaa_types.h>
#include <isphal/utils/InstanceTemplate.h>
#include <isphalimp/utils/ExifSwTag.h>
#include <mtkcam-impl/utils/std/TracePlatform.h>  // CAM_TRACE_NAME

#include <lsc/ILscTable.h>
#include <mtkcam-core/aaa/lsc_mgr/include/LscMgrApiStruct.h>

#include <memory>
#include <unordered_map>
#include <utility>
#include <vector>

// using namespace NSIspTuning;
#define MY_INST std::weak_ptr<IspLscMgr>
typedef std::pair<size_t, uint64_t> myIns;
struct my_hash {
  std::size_t operator()(const myIns& ins) const {
    return ins.first ^ ins.second;
  }
};
static std::unordered_map<myIns, MY_INST, my_hash> gMultitonIspLscMgr;
static std::mutex g_multiton_lock;

namespace NSIspTuning {

std::shared_ptr<IspLscMgr> IspLscMgr::createInstance(uint32_t const sensor_idx,
                                                     uint64_t const user_id) {
  std::lock_guard<std::mutex> lock(g_multiton_lock);

  std::shared_ptr<IspLscMgr> rSingleton =
      gMultitonIspLscMgr[std::make_pair(sensor_idx, user_id)].lock();

  if (rSingleton.get() == nullptr) {
    rSingleton = std::shared_ptr<IspLscMgr>(new IspLscMgr(sensor_idx, user_id));

    gMultitonIspLscMgr[std::make_pair(sensor_idx, user_id)] = rSingleton;

    HAL_LLD0("allocate instance for idx %d, user id %lu, addr (%p)",
             sensor_idx, user_id, rSingleton.get());
  }

  return rSingleton;
}

std::shared_ptr<IspLscMgr> IspLscMgr::getInstance(uint32_t const sensor_idx,
                                                  uint64_t const user_id) {
  std::lock_guard<std::mutex> lock(g_multiton_lock);

  std::shared_ptr<IspLscMgr> rSingleton =
      gMultitonIspLscMgr[std::make_pair(sensor_idx, user_id)].lock();

  if (rSingleton.get() != nullptr) {
    return rSingleton;
  } else {
    HAL_LLE0("You must create instance before get !!! (%d, %lu)", sensor_idx,
             user_id);

    return nullptr;
  }
}

isp_fwra_out IspLscMgr::fwAlgocalculateRA(
    FW_RA_INPUT_INFO_T& fwRaInput,
    mtk::isphal::v1_0::IspBlockControl* ctrl,
    IDXCACHE_STAGE e_stage) {
  isp_fwra_out RA_out = {};

  // get exif pointer
  SW_RA_EXIF* p_exif = nullptr;
  if (e_stage == NSIspTuning::IDXCACHE_STAGE_P1 &&
      ctrl->base->RgbwModeInfo.fgWpath) {
    p_exif = reinterpret_cast<SW_RA_EXIF*>(
        GET_SW_TAG_POINTER(RA, sizeof(SW_RA_EXIF), ctrl->pIspSwTagsWpath));
  } else {
    p_exif = reinterpret_cast<SW_RA_EXIF*>(
        GET_SW_TAG_POINTER(RA, sizeof(SW_RA_EXIF), ctrl->pIspSwTags));
  }

  switch (ctrl->base_3a->lsc_info.lscApiMode) {
    case E_LSC_API_MTK_MODE:
      RA_out = get_ra_main(fwRaInput, p_exif);
      break;
    case E_LSC_API_CUSTOM_MODE:
      RA_out = m_pIspLscMgrCustom->calculateCustomRA(fwRaInput, ctrl);
      break;
    default:
      HAL_LLSUE1("undefined mode(%d), use LscMgrMTK as default",
                 ctrl->base_3a->lsc_info.lscApiMode);
      RA_out = get_ra_main(fwRaInput, p_exif);
      break;
  }

  return RA_out;
}

void IspLscMgr::updateTable(CALC_ISP_SHADING_TABLE_INPUT_T& input) {
  mtk::isphal::v1_0::IspBlockControl* ctrl = input.ctrl;
  HAL_LLSUD2_IF(m_debug, "lscApiMode(%d)", ctrl->base_3a->lsc_info.lscApiMode);

  switch (ctrl->base_3a->lsc_info.lscApiMode) {
    case E_LSC_API_MTK_MODE:
      HAL_LLSUD2_IF(m_debug, "updateTable input: e_stage(%d)", input.e_stage);
      (IDXCACHE_STAGE_P2 == input.e_stage || ctrl->base->is_camsys_reprocess)
          ? calculateTSFPLUSP2(input)
          : calculateTSFPLUSP1(input);
      break;
    case E_LSC_API_CUSTOM_MODE:
      if (IDXCACHE_STAGE_P2 == input.e_stage) {
        m_pIspLscMgrCustom->calculateCustomShadingTable(ctrl, input.tsfParaExt,
                                                        input.lscTbl);
      }
      break;
    default:
      (IDXCACHE_STAGE_P1 == input.e_stage) ? calculateTSFPLUSP1(input)
                                           : calculateTSFPLUSP2(input);
      HAL_LLSUE1("undefined mode(%d), use LscMgrMTK as default",
                 ctrl->base_3a->lsc_info.lscApiMode);
      break;
  }
}

void IspLscMgr::calculateTSFPLUSP1(CALC_ISP_SHADING_TABLE_INPUT_T& input) {
  if (m_eSensorMode < 0) {
    m_stepCountOfUpdateRate =
        input.lscPara.LSC_PARA_TBL[LSC_PARA_REV_TSF_UPDATE_RATE];
    m_curStep = m_stepCountOfUpdateRate;
    memcpy(m_shadingData.EnableReserved, &(input.lscEn),
           sizeof(isp_lscen_Param));
  }

  // force return when vra off
  if (!input.lscEn.LSC_EN_TBL[LSC_EN_REV_VRA])
    return;

  mtk::isphal::v1_0::IspBlockControl* ctrl = input.ctrl;

  if (m_curStep == m_stepCountOfUpdateRate ||
      m_eSensorMode !=
        ctrl->base->rMapping_Info_with_sys_info.mapping_info.eSensorMode) {
    // prepare input for TSF_Plus

    TSF_PLUS_CONF tsf_plus_struct = {};
    if (m_eSensorMode !=
          ctrl->base->rMapping_Info_with_sys_info.mapping_info.eSensorMode) {
      tsf_plus_struct.init_hw_coef_prev = nullptr;
      m_curStep = m_stepCountOfUpdateRate;
      m_eSensorMode =
        ctrl->base->rMapping_Info_with_sys_info.mapping_info.eSensorMode;
    } else {
      tsf_plus_struct.init_hw_coef_prev =
          reinterpret_cast<uint32_t*>(m_previousTbl.data());
    }
    tsf_plus_struct.init_hw_coef = reinterpret_cast<uint32_t*>(input.lscTbl);
    tsf_plus_struct.trfm.input.grid_x = input.xBlockNum + 1;
    tsf_plus_struct.trfm.input.grid_y = input.yBlockNum + 1;
    // disable cns in p1 path
    tsf_plus_struct.flow_cns_en = 0;

    fwAlgoCalculateTSFPLUS(input, tsf_plus_struct);

    ::memcpy(m_previousTbl.data(), input.lscTbl, MTK_IMG_LSCI_TABLE_SIZE);
  } else {
    ::memcpy(input.lscTbl, m_previousTbl.data(), MTK_IMG_LSCI_TABLE_SIZE);
  }
  m_curStep = (m_curStep >= m_stepCountOfUpdateRate) ? 0 : m_curStep + 1;
}
void IspLscMgr::calculateTSFPLUSP2(CALC_ISP_SHADING_TABLE_INPUT_T& input) {
  mtk::isphal::v1_0::IspBlockControl* ctrl = input.ctrl;
  TSF_PLUS_CONF tsf_plus_struct = {};
  tsf_plus_struct.init_hw_coef_prev = nullptr;
  const bool wPathLsc = ctrl->base_imgsys->RgbwModeInfo.rgbwMode &&
                        ctrl->base_imgsys->RgbwModeInfo.fgWpath;
  uint8_t* shading_table =
      wPathLsc ? const_cast<uint8_t*>(ctrl->base_shading_table_w)
               : const_cast<uint8_t*>(ctrl->base_shading_table);
  tsf_plus_struct.init_hw_coef = reinterpret_cast<uint32_t*>(
      shading_table + sizeof(ILscTable::Config) + sizeof(ILscTable::RsvdData));
  ILscTable::Config cfg;
  ::memcpy(&cfg, shading_table, sizeof(ILscTable::Config));
  tsf_plus_struct.trfm.input.grid_x = cfg.i4GridX;
  tsf_plus_struct.trfm.input.grid_y = cfg.i4GridY;
  // enable cns in p2 path
  char cns_log[1024];
  int32_t cns_log_len = snprintf(
      cns_log, sizeof(cns_log),
      "CNS(is_camsys_reprocess:%d eAction:%d width:%lu height:%lu) ",
      ctrl->base->is_camsys_reprocess,
      ctrl->base_imgsys->rMapping_Info_with_sys_info.mapping_info.eAction,
      ctrl->base_imgsys->rCropRzInfo.imgsys_in_size.width(),
      ctrl->base_imgsys->rCropRzInfo.imgsys_in_size.height());
  if (ctrl->base->is_camsys_reprocess || !input.swTopCnsEn || wPathLsc)
    tsf_plus_struct.flow_cns_en = 0;
  else
    tsf_plus_struct.flow_cns_en = 1;

  // capture temproal smooth
  tsf_plus_struct.skip_cap_tmp_smth =
      (!input.temp_smooth_info.is_valid);
  tsf_plus_struct.prev_cap_hw_coef =
      reinterpret_cast<int*>(input.temp_smooth_info.p_last_shading_table);
  tsf_plus_struct.prev_cap_tsfso_buffer =
      reinterpret_cast<int*>(input.temp_smooth_info.p_last_tsfso);
  tsf_plus_struct.prev_cap_frame = input.temp_smooth_info.last_frame_num;
  tsf_plus_struct.cur_mv_shift_sum_x = input.temp_smooth_info.mv_sum_x;
  tsf_plus_struct.cur_mv_shift_sum_y = input.temp_smooth_info.mv_sum_y;
  tsf_plus_struct.cur_cap_frame = ctrl->base->u8Id;

  // Log of temporal smooth
  char temp_sm_log[1024];
  int32_t temp_sm_log_len = snprintf(
      temp_sm_log, sizeof(temp_sm_log),
      "TemporalSmooth(skip:%d cur_cap_frm:%d prev_cap_frm:%d "
      "mv_sum_x:%f mv_sum_y:%f) ",
      tsf_plus_struct.skip_cap_tmp_smth,
      tsf_plus_struct.cur_cap_frame,
      tsf_plus_struct.prev_cap_frame,
      tsf_plus_struct.cur_mv_shift_sum_x,
      tsf_plus_struct.cur_mv_shift_sum_y);

  // P1/TRAW faceInfo
  tsf_plus_struct.face_num = ctrl->base->rFdInfo.FaceNum;
  memcpy(tsf_plus_struct.face_rect, ctrl->base->rFdInfo.rect,
      sizeof(tsf_plus_struct.face_rect));

  // P1/TRAW tsf info
  tsf_plus_struct.pIn_TSF_Prior2_Gain =
      reinterpret_cast<int32_t*>(input.tsf_prior2_gain);

  // P1/TRAW CCM tuning info
  tsf_plus_struct.pIn_CCM_matrix =
      reinterpret_cast<int*>(&(ctrl->base->ccm_info.matrix.element[0]));
  tsf_plus_struct.CCM_ACC = ctrl->ccm_aac;

  // P1/TRAW GGM tuning info
  tsf_plus_struct.pIn_GGM_LUT =
      reinterpret_cast<int*>(&(ctrl->base->ggm_info.ggm_lut[0]));
  tsf_plus_struct.GGM_LUT_END_VAR = ctrl->base->ggm_info.ggm_end_var;

  // Log of temporal smooth
  char debug_log[1024];
  int32_t debug_log_len = snprintf(
      debug_log, sizeof(debug_log),
      "face_num(%d) face_rect(%d,%d,%d,%d) "
      "tsf_prior2_gain(%p) "
      "ccm_matrix(%d,%d,%d,%d) ccm_acc(%d) "
      "ggm_lut(%d,%d,%d,%d) ggm_lut_end_var(%d)",
      tsf_plus_struct.face_num,
      tsf_plus_struct.face_rect[0][0], tsf_plus_struct.face_rect[0][1],
      tsf_plus_struct.face_rect[0][2], tsf_plus_struct.face_rect[0][3],
      tsf_plus_struct.pIn_TSF_Prior2_Gain,
      tsf_plus_struct.pIn_CCM_matrix[0],
      tsf_plus_struct.pIn_CCM_matrix[1],
      tsf_plus_struct.pIn_CCM_matrix[2],
      tsf_plus_struct.pIn_CCM_matrix[3],
      tsf_plus_struct.CCM_ACC,
      tsf_plus_struct.pIn_GGM_LUT[0],
      tsf_plus_struct.pIn_GGM_LUT[1],
      tsf_plus_struct.pIn_GGM_LUT[2],
      tsf_plus_struct.pIn_GGM_LUT[3],
      tsf_plus_struct.GGM_LUT_END_VAR);

  if (cns_log_len >= 0 && temp_sm_log_len >= 0 && debug_log_len >= 0) {
    HAL_LLI1("%s %s %s", cns_log, temp_sm_log, debug_log);
  } else {
    HAL_LLW1("snprintf fail !");
  }

  fwAlgoCalculateTSFPLUS(input, tsf_plus_struct);
  if (!ctrl->base_imgsys->rCropRzInfo.bP1_FullSize ||
      ctrl->base_imgsys->rCropRzInfo.bP2In_SW_Crop_En) {
    fwAlgoCalculateP2Crop(input, tsf_plus_struct);
  }
}
void IspLscMgr::fwAlgoCalculateTSFPLUS(CALC_ISP_SHADING_TABLE_INPUT_T& input,
                                       TSF_PLUS_CONF& tsf_plus_struct) {
  CAM_TRACE_NAME("fwAlgoCalculateTSFPLUS");
  std::array<uint8_t, MTK_IMG_LSCI_TABLE_SIZE> outputTbl = {};
  mtk::isphal::v1_0::IspBlockControl* ctrl = input.ctrl;
  uint8_t* tsfo_buffer = const_cast<uint8_t*>(input.tsfso_r1);

  tsf_plus_struct.tsfso_buffer = reinterpret_cast<uint32_t*>(tsfo_buffer);
  tsf_plus_struct.tsf_para = reinterpret_cast<int*>(&input.tsfPara);
  tsf_plus_struct.atNVRAM_LSC_info.TSF_extend_para =
      reinterpret_cast<NVRAM_CAMERA_SHADING_TSF_EXTEND_STRUCT*>(
          &input.tsfParaExt);
  tsf_plus_struct.atNVRAM_LSC_info.SHADING_DATA = &m_shadingData;

  tsf_plus_struct.p_tsfplus_outinfo = m_out_info.get();

  tsf_plus_struct.trfm.input.img_width = ctrl->base->rCropRzInfo.sTGout.width();
  tsf_plus_struct.trfm.input.img_height =
      ctrl->base->rCropRzInfo.sTGout.height();
  tsf_plus_struct.LscRA = ctrl->lsc_ra;
  tsf_plus_struct.awb_isLock[0] = ctrl->base->awb_info.awb_lock;
  tsf_plus_struct.tsfso_width = TSFS_BLOCK_WIDTH;
  tsf_plus_struct.tsfso_height = TSFS_BLOCK_HEIGHT;

  tsf_plus_struct.en_log = m_logEnAlg;

  HAL_LLSUD2_IF(
      m_debug,
      "TSF_Plus input: init_hw_coef_prev(%p), init_hw_coef(%p), tsf_para(%p), "
      "tsfso_buffer(%p), grid_x(%d), grid_y(%d), img_width(%d), "
      "img_height(%d), TSF_extend_para(%p), SHADING_DATA(%p), LscRA(%d), "
      "awb_isLock(%d), en_log(%d), flow_cns_en(%d)",
      tsf_plus_struct.init_hw_coef_prev, tsf_plus_struct.init_hw_coef,
      tsf_plus_struct.tsf_para, tsf_plus_struct.tsfso_buffer,
      tsf_plus_struct.trfm.input.grid_x, tsf_plus_struct.trfm.input.grid_y,
      tsf_plus_struct.trfm.input.img_width,
      tsf_plus_struct.trfm.input.img_height,
      tsf_plus_struct.atNVRAM_LSC_info.TSF_extend_para,
      tsf_plus_struct.atNVRAM_LSC_info.SHADING_DATA, tsf_plus_struct.LscRA,
      tsf_plus_struct.awb_isLock[0], tsf_plus_struct.en_log,
      tsf_plus_struct.flow_cns_en);

  LSC_RESULT tsfPlusResult = S_LSC_CONVERT_OK;
  ShadingTrans shadingTransIns;
  tsfPlusResult = shadingTransIns.TSF_Plus(
      reinterpret_cast<uint32_t*>(outputTbl.data()), tsf_plus_struct);
  if (tsfPlusResult != S_LSC_CONVERT_OK) {
    HAL_LLSUE1("TSF_Plus transform fail, restore to original table");
    ::memcpy(outputTbl.data(), tsf_plus_struct.init_hw_coef,
             MTK_IMG_LSCI_TABLE_SIZE);
  } else {
    INdd* ndd = INdd::getInstance();
    if (ndd && ndd->is_enable_ndd()) {
      ndd->submit_request(ctrl->base_imgsys->rNdd_info.ndd_category,
                          NSCam::TuningUtils::eModule::kFW_TSF_TSFPLUS_OUTINFO,
                          ctrl->base_imgsys->rNdd_info.ndd_data,
                          tsf_plus_struct.p_tsfplus_outinfo,
                          sizeof(TSF_PLUS_OUTINFO));
    }
  }

  bool enableTSF_Plus = mtk::isphal::GET_PROP("vendor.debug.tsfplus.enable", 1);

  if (enableTSF_Plus) {
    ::memcpy(input.lscTbl, outputTbl.data(), MTK_IMG_LSCI_TABLE_SIZE);

    if (ctrl->pIspSwTags) {
      // Exif for TSFPLUS
      void* p_exif = reinterpret_cast<void*>(
          GET_SW_TAG_POINTER(TSFPLUS, sizeof(tsf_plus_struct.EXIF),
                            ctrl->pIspSwTags));
      HALISP_ASSERT(p_exif, "Exif size mismatch: TSFPLUS real(%lu)",
                    sizeof(tsf_plus_struct.EXIF));
      ::memcpy(p_exif, tsf_plus_struct.EXIF, sizeof(tsf_plus_struct.EXIF));
    }
  } else {
    ::memcpy(input.lscTbl, tsf_plus_struct.init_hw_coef,
             MTK_IMG_LSCI_TABLE_SIZE);
  }
}

void IspLscMgr::fwAlgoCalculateP2Crop(CALC_ISP_SHADING_TABLE_INPUT_T& input,
                                      TSF_PLUS_CONF& tsf_plus_struct) {
  mtk::isphal::v1_0::IspBlockControl* ctrl = input.ctrl;
  mtk::isphal::Rectangle crop_region_TG = {};
  if (ctrl->base_imgsys->rCropRzInfo.bP2In_SW_Crop_En &&
      !ctrl->base_imgsys->rCropRzInfo.bP1_FullSize) {
    float rtow =
      static_cast<float>(ctrl->base_imgsys->rCropRzInfo.rP1_OutSize.width()) /
      ctrl->base_imgsys->rCropRzInfo.rP1_Crop.size().width();
    float rtoh =
      static_cast<float>(ctrl->base_imgsys->rCropRzInfo.rP1_OutSize.height()) /
      ctrl->base_imgsys->rCropRzInfo.rP1_Crop.size().height();
    crop_region_TG.pos().x() =
        ctrl->base_imgsys->rCropRzInfo.rP2In_SW_Crop.pos().x() / rtow +
        ctrl->base_imgsys->rCropRzInfo.rP1_Crop.pos().x();
    crop_region_TG.pos().y() =
        ctrl->base_imgsys->rCropRzInfo.rP2In_SW_Crop.pos().y() / rtoh +
        ctrl->base_imgsys->rCropRzInfo.rP1_Crop.pos().y();
    crop_region_TG.size().width() =
        ctrl->base_imgsys->rCropRzInfo.rP2In_SW_Crop.size().width() / rtow;
    crop_region_TG.size().height() =
        ctrl->base_imgsys->rCropRzInfo.rP2In_SW_Crop.size().height() / rtoh;
  } else if (ctrl->base_imgsys->rCropRzInfo.bP2In_SW_Crop_En &&
             ctrl->base_imgsys->rCropRzInfo.bP1_FullSize) {
    crop_region_TG.pos().x() =
        ctrl->base_imgsys->rCropRzInfo.rP2In_SW_Crop.pos().x();
    crop_region_TG.pos().y() =
        ctrl->base_imgsys->rCropRzInfo.rP2In_SW_Crop.pos().y();
    crop_region_TG.size().width() =
        ctrl->base_imgsys->rCropRzInfo.rP2In_SW_Crop.size().width();
    crop_region_TG.size().height() =
        ctrl->base_imgsys->rCropRzInfo.rP2In_SW_Crop.size().height();
  } else if (!ctrl->base_imgsys->rCropRzInfo.bP2In_SW_Crop_En &&
             !ctrl->base_imgsys->rCropRzInfo.bP1_FullSize) {
    crop_region_TG.pos().x() =
        ctrl->base_imgsys->rCropRzInfo.rP1_Crop.pos().x();
    crop_region_TG.pos().y() =
        ctrl->base_imgsys->rCropRzInfo.rP1_Crop.pos().y();
    crop_region_TG.size().width() =
        ctrl->base_imgsys->rCropRzInfo.rP1_Crop.size().width();
    crop_region_TG.size().height() =
        ctrl->base_imgsys->rCropRzInfo.rP1_Crop.size().height();
  }

  HAL_LLSUD2_IF(
      m_debug,
      "Input (%d x %d) -> Output (%lu x %lu) -> Grid(%d x %d), "
      "Crop(%d, %d, %lu, %lu)",
      tsf_plus_struct.trfm.input.img_width,
      tsf_plus_struct.trfm.input.img_height,
      ctrl->base_imgsys->rCropRzInfo.imgsys_in_size.width(),
      ctrl->base_imgsys->rCropRzInfo.imgsys_in_size.height(),
      tsf_plus_struct.trfm.input.grid_x, tsf_plus_struct.trfm.input.grid_y,
      crop_region_TG.pos().x(), crop_region_TG.pos().y(),
      crop_region_TG.size().width(), crop_region_TG.size().height());
  if (crop_region_TG.size().width() == ctrl->base->rCropRzInfo.sTGout.width() &&
      crop_region_TG.size().height() ==
          ctrl->base->rCropRzInfo.sTGout.height()) {
    HAL_LLSUD2_IF(m_debug, "No need to do shading transform");
  } else {
    std::array<uint8_t, MTK_IMG_LSCI_TABLE_SIZE> inputTbl;
    ::memcpy(inputTbl.data(), input.lscTbl, MTK_IMG_LSCI_TABLE_SIZE);
    ShadingTrans shadingTransIns;
    LSC_WORKBUF_SIZE lscWorkBufSize = {};
    lscWorkBufSize.in_x_max_grid_num =
        input.lscPara.LSC_PARA_TBL[LSC_PARA_REV_MAX_GRID_X];
    lscWorkBufSize.in_y_max_grid_num =
        input.lscPara.LSC_PARA_TBL[LSC_PARA_REV_MAX_GRID_Y];
    shadingTransIns.shading_get_workbuf_size(&lscWorkBufSize);
    std::unique_ptr<uint8_t[]> workingBuffer =
        std::make_unique<uint8_t[]>(lscWorkBufSize.out_trans_work_buf_size);

    ::memset(workingBuffer.get(), 0,
             lscWorkBufSize.out_trans_work_buf_size * sizeof(uint8_t));
    SHADING_TRFM_CONF trfmConf = {};
    trfmConf.en_log = m_logEnAlg;
    trfmConf.working_buff_addr = workingBuffer.get();
    trfmConf.working_buff_size = lscWorkBufSize.out_trans_work_buf_size;
    trfmConf.afn = SHADING_AFN_R0D;

    trfmConf.input.img_width = tsf_plus_struct.trfm.input.img_width;
    trfmConf.input.img_height = tsf_plus_struct.trfm.input.img_height;
    trfmConf.input.offset_x = 0;
    trfmConf.input.offset_y = 0;
    trfmConf.input.crop_width = tsf_plus_struct.trfm.input.img_width;
    trfmConf.input.crop_height = tsf_plus_struct.trfm.input.img_height;
    trfmConf.input.bayer = BAYER_B;
    trfmConf.input.grid_x = tsf_plus_struct.trfm.input.grid_x;  // Input gain
    trfmConf.input.grid_y = tsf_plus_struct.trfm.input.grid_y;  // Input gain
    trfmConf.input.table =
        reinterpret_cast<uint32_t*>(inputTbl.data());  // Input gain
    trfmConf.input.data_type = SHADING_TYPE_COEFF;

    // output width, resize from input width
    trfmConf.output.img_width =
        ctrl->base_imgsys->rCropRzInfo.imgsys_in_size.width();
    // output height, resize from input height
    trfmConf.output.img_height =
        ctrl->base_imgsys->rCropRzInfo.imgsys_in_size.height();
    trfmConf.output.offset_x = crop_region_TG.pos().x();           // crop
    trfmConf.output.offset_y = crop_region_TG.pos().y();           // crop
    trfmConf.output.crop_width = crop_region_TG.size().width();    // crop
    trfmConf.output.crop_height = crop_region_TG.size().height();  // crop
    trfmConf.output.bayer = BAYER_B;
    trfmConf.output.grid_x =
        tsf_plus_struct.trfm.input.grid_x;  // output gain (alwasy 16x16)
    trfmConf.output.grid_y = tsf_plus_struct.trfm.input.grid_y;  // output gain
    trfmConf.output.table =
        reinterpret_cast<uint32_t*>(input.lscTbl);  // output gain
    trfmConf.output.data_type = SHADING_TYPE_COEFF;
    LSC_RESULT result = shadingTransIns.shading_transform_unpacked(trfmConf);
    if (S_LSC_CONVERT_OK != result) {
      HAL_LLSUE1("Transform fail, restore to original table");
      ::memcpy(input.lscTbl, inputTbl.data(), MTK_IMG_LSCI_TABLE_SIZE);
    }
  }
}
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
//
//++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++
};  // namespace NSIspTuning
