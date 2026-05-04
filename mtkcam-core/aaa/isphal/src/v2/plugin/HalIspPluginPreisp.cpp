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

// For Metadata
#include <mtkcam-interfaces/utils/TuningUtils/FileDumpNamingRule.h>
#include <mtkcam-interfaces/utils/metadata/client/mtk_metadata_tag.h>
#include <mtkcam-interfaces/utils/metadata/hal/mtk_platform_metadata_tag.h>

// metadata helper
#include <public/aaa_hal_common.h>

// For systrace
#include <aaa_trace.h>
#include <mtkcam-interfaces/utils/std/Trace.h>

// v4l2 header
#define LOG_TAG "HalIspPluginPreisp"
#include <isphalimp/utils/Log.h>         // MTKISPHAL_LOGE
#include <isphalimp/utils/Properties.h>  // mtk::isphal::GET_PROP
#include <HalIspPluginPreisp.h>

#include <ShadingLinkUtil.h>

// feature stage
#include <tuning_mapping/cam_idx_struct_ext.h>

// std c++
#include <algorithm>  // std max
#include <memory>     // std make_unique
#include <mutex>      // std mutex
#include <string>     // std string
#include <tuple>
#include <unordered_set>  // std unordered_set
#include <utility>        // std pair
#include <vector>         // std vector

static mtk::ispcf::HalIspPluginPreispFactory g_pluginFactory;

static std::unordered_set<mtk::ispcf::Tup, mtk::ispcf::tuple_hash>
    g_select_method = {};

mtk::ispcf::HalIspPluginPreisp::HalIspPluginPreisp(MINT32 const i4SensorIdx)
    : HalIspPluginBase(i4SensorIdx, &g_select_method), m_logEn(false) {}

std::shared_ptr<mtk::ispcf::IHalIspPlugin>
mtk::ispcf::HalIspPluginPreispFactory::
createPlugin(int32_t sensor_idx) {
  return std::make_shared<
    mtk::ispcf::HalIspPluginPreisp>(sensor_idx);
}

bool mtk::ispcf::HalIspPluginPreisp::isMatchPluginCamSys(
    const std::tuple<int, int, int, int>& /*method*/,
    const mtk_hal3a_metaset& /*control_from_camsys*/) {
  return mtk::isphal::GET_PROP("vendor.debug.pluginpreisp.enable", 0);
}

bool mtk::ispcf::HalIspPluginPreisp::updateCamsysResult(
    uint64_t frmId,
    const mtk_frame_info& frame_info,
    ISP_CAMERA_INFO& ispCameraInfo,
    mtk_hal3a_metaset* result) {
    mtk::isphal::v1_0::IspPerframeControl* pCaminfoBuf = ispCameraInfo.cam_info;
  mtk::isphal::v1_0::IspReadOnlyControl* pCaminfoBuf_3a =
      ispCameraInfo.cam_info_3a;
  auto pIspData = frame_info.pIspDataResult;
  MTKISPHAL_LOGD_IF(m_logEn, "[+]");
  if (pIspData != nullptr) {
    if (pIspData->obEnable) {
      pCaminfoBuf->obc_ofst[0] = pIspData->mBlcRes.ob;
      pCaminfoBuf->obc_ofst[1] = pIspData->mBlcRes.ob;
      pCaminfoBuf->obc_ofst[2] = pIspData->mBlcRes.ob;
      pCaminfoBuf->obc_ofst[3] = pIspData->mBlcRes.ob;
    }
    if (pIspData->lscEnable) {
      CALC_SLK_SHAPE_INPUT_T slkInput = {
          .raw_wd = (unsigned int)pCaminfoBuf->rCropRzInfo.sTGout.width(),
          .raw_ht = (unsigned int)pCaminfoBuf->rCropRzInfo.sTGout.height(),
          .in_grid_x = 17,
          .in_grid_y = 13,
          .baseGain = 1024,
          .gridGain = const_cast<int32_t*>(preISPSampleGainTable),
          .log_en = true};
      SL2_PARAM_STRUCT slkResult = {};
      callCalcSlkShape(slkInput, slkResult);
      lsc_sl2_info_t& sl2_info = pCaminfoBuf_3a->lsc_info.sl2_info;
      sl2_info = {.i4CenterX = (uint32_t)slkResult.SL2_CENTR_X,
                  .i4CenterY = (uint32_t)slkResult.SL2_CENTR_Y,
                  .i4R0 = (uint32_t)slkResult.SL2_RR_0,
                  .i4R1 = (uint32_t)slkResult.SL2_RR_1,
                  .i4R2 = (uint32_t)slkResult.SL2_RR_2,
                  .i4Gain0 = (uint32_t)slkResult.SL2_GAIN_0,
                  .i4Gain1 = (uint32_t)slkResult.SL2_GAIN_1,
                  .i4Gain2 = (uint32_t)slkResult.SL2_GAIN_2,
                  .i4Gain3 = (uint32_t)slkResult.SL2_GAIN_3,
                  .i4Gain4 = (uint32_t)slkResult.SL2_GAIN_4,
                  .i4SetZero = (uint32_t)slkResult.SL2_SET_ZERO};
      ::memcpy(pCaminfoBuf_3a->lsc_info.resultGainTable, &preISPSampleGainTable,
               sizeof(preISPSampleGainTable));
      pCaminfoBuf_3a->lsc_info.lscApiMode = 2;
    }
    if (pIspData->isYuvFmt) {
      memcpy(pCaminfoBuf->ccm_info.matrix.element, pIspData->ispCcm,
             sizeof(pIspData->ispCcm));
      MTKISPHAL_LOGD_IF(m_logEn, "CCM info (%d)(%d)",
                  pCaminfoBuf->ccm_info.matrix.element[0],
                  pCaminfoBuf->ccm_info.matrix.element[1]);
    }
  } else {
    MTKISPHAL_LOGD_IF(m_logEn, "No preisp data, return");
  }
  return true;
}

bool mtk::ispcf::HalIspPluginPreisp::doCamSysPostProc(
    uint64_t frmId,
    const std::vector<mtk::hal3a::v1_0::mtk_hal3a_metaset*>& requestQ,
    const isphal::IspTuningCamsysControl& tuning_control,
    isphal::IspTuningBufferP1& tuning_data) {
  m_logEn = mtk::isphal::GET_PROP("vendor.debug.pluginpreisp.log", 0);
  mtk_cam_uapi_meta_raw_stats_cfg* reg_out =
      reinterpret_cast<mtk_cam_uapi_meta_raw_stats_cfg*>(
          tuning_data.p1_meta_buffer.getVa());

  // disable modules in plugin
  if (0 == m_sensor_idx) {
  reg_out->prot.obc_r1_enable = 0;
  reg_out->prot.obc_r2_enable = 0;
#ifndef ISP_HAL_MT6879
  reg_out->prot.obc_r3_enable = 0;
#endif
  reg_out->prot.bpc_r1_enable = 0;
  reg_out->prot.bpc_r2_enable = 0;
#ifndef ISP_HAL_MT6879
  reg_out->prot.bpc_r3_enable = 0;
#endif
  reg_out->prot.ltm_enable = 0;
  reg_out->prot.ltms_enable = 0;
  reg_out->prot.lsc_enable = 0;
  }

#ifdef ISP_HAL_MT6879
  MTKISPHAL_LOGD_IF(
      m_logEn,
      "[FrameNo: %u] EN: "
      "lsc(%d), ltm(%d), ltms(%d), "
      "bpc(r1:%d/r2:%d), "
      "obc(r1:%d/r2:%d), ccm(r1:%d/r2:%d/r3:%d), "
      "ggm(r1:%d/r2:%d/r3:%d), g2c(r1:%d/r2:%d/r3:%d), ",
      static_cast<uint32_t>(frmId), reg_out->prot.lsc_enable,
      reg_out->prot.ltm_enable, reg_out->prot.ltms_enable,
      reg_out->prot.bpc_r1_enable, reg_out->prot.bpc_r2_enable,
      reg_out->prot.obc_r1_enable, reg_out->prot.obc_r2_enable,
      reg_out->prot.ccm_r1_enable, reg_out->prot.ccm_r2_enable,
      reg_out->prot.ccm_r3_enable, reg_out->prot.ggm_r1_tuning_enable,
      reg_out->prot.ggm_r2_tuning_enable, reg_out->prot.ggm_r3_tuning_enable,
      reg_out->prot.g2c_r1_enable, reg_out->prot.g2c_r2_enable,
      reg_out->prot.g2c_r3_enable);
#else
  MTKISPHAL_LOGD_IF(
      m_logEn,
      "[FrameNo: %u] EN: "
      "lsc(%d), ltm(%d), ltms(%d), "
      "bpc(r1:%d/r2:%d/r3:%d), "
      "obc(r1:%d/r2:%d/r3:%d), ccm(r1:%d/r2:%d/r3:%d), "
      "ggm(r1:%d/r2:%d/r3:%d), g2c(r1:%d/r2:%d/r3:%d), ",
      static_cast<uint32_t>(frmId), reg_out->prot.lsc_enable,
      reg_out->prot.ltm_enable, reg_out->prot.ltms_enable,
      reg_out->prot.bpc_r1_enable, reg_out->prot.bpc_r2_enable,
      reg_out->prot.bpc_r3_enable, reg_out->prot.obc_r1_enable,
      reg_out->prot.obc_r2_enable, reg_out->prot.obc_r3_enable,
      reg_out->prot.ccm_r1_enable, reg_out->prot.ccm_r2_enable,
      reg_out->prot.ccm_r3_enable, reg_out->prot.ggm_r1_tuning_enable,
      reg_out->prot.ggm_r2_tuning_enable, reg_out->prot.ggm_r3_tuning_enable,
      reg_out->prot.g2c_r1_enable, reg_out->prot.g2c_r2_enable,
      reg_out->prot.g2c_r3_enable);
#endif

  return true;
}
