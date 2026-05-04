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
#include <mtkcam-interfaces/utils/metadata/client/mtk_metadata_tag.h>
#include <mtkcam-interfaces/utils/metadata/hal/mtk_platform_metadata_tag.h>
#include <mtkcam-interfaces/utils/TuningUtils/FileDumpNamingRule.h>
#include <mtkcam-interfaces/utils/cat/CamAutoTestLogger.h>

// metadata helper
#include <public/aaa_hal_common.h>

// For systrace
#include <mtkcam-interfaces/utils/std/Trace.h>
#include <aaa_trace.h>

// v4l2 header
#define LOG_TAG "HalIspPluginVsdof"
#include <isphalimp/utils/Log.h>         // MTKISPHAL_LOGE
#include <Log_util.h>
#include <isphalimp/utils/ExifSwTag.h>
#include <isphalimp/utils/Properties.h>  // mtk::isphal::GET_PROP
#include <HalIspPluginVsdof.h>

// feature stage
#include <tuning_mapping/cam_idx_struct_ext.h>

#include <ITuningDataProvider.h>
#include <BasicModule/auto/isp/isp_db_Type.h>
#include <fw_tnr/isp_tnrfw.h>

// std c++
#include <algorithm>      // std max
#include <memory>         // std make_unique
#include <mutex>          // std mutex
#include <utility>        // std pair
#include <vector>         // std vector
#include <string>         // std string
#include <unordered_set>  // std unordered_set


static mtk::ispcf::HalIspPluginVsdofFactory pluginFactory;
using mtk::isphal::v1::ITuningDataProvider;

static std::unordered_set<mtk::ispcf::Tup, mtk::ispcf::tuple_hash>
  g_select_method = {
    std::make_tuple(NSIspTuning::EFeature_Preview_vsdof_bayerbayer,
                    NSIspTuning::EStage_TR_FE1_M),
    std::make_tuple(NSIspTuning::EFeature_Preview_vsdof_eis_bayerbayer,
                    NSIspTuning::EStage_TR_FE1_M),
    std::make_tuple(NSIspTuning::EFeature_Video_vsdof_bayerbayer,
                    NSIspTuning::EStage_TR_FE1_M),
    std::make_tuple(NSIspTuning::EFeature_Video_vsdof_eis_bayerbayer,
                    NSIspTuning::EStage_TR_FE1_M),
    std::make_tuple(NSIspTuning::EFeature_Preview_vsdof_bayerbayer,
                    NSIspTuning::EStage_TR_FE1_S),
    std::make_tuple(NSIspTuning::EFeature_Preview_vsdof_eis_bayerbayer,
                    NSIspTuning::EStage_TR_FE1_S),
    std::make_tuple(NSIspTuning::EFeature_Video_vsdof_bayerbayer,
                    NSIspTuning::EStage_TR_FE1_S),
    std::make_tuple(NSIspTuning::EFeature_Video_vsdof_eis_bayerbayer,
                    NSIspTuning::EStage_TR_FE1_S),
    std::make_tuple(NSIspTuning::EFeature_Preview_vsdof_bayerbayer,
                    NSIspTuning::EStage_WPE_DPEI_M),
    std::make_tuple(NSIspTuning::EFeature_Preview_vsdof_eis_bayerbayer,
                    NSIspTuning::EStage_WPE_DPEI_M),
    std::make_tuple(NSIspTuning::EFeature_Video_vsdof_bayerbayer,
                    NSIspTuning::EStage_WPE_DPEI_M),
    std::make_tuple(NSIspTuning::EFeature_Video_vsdof_eis_bayerbayer,
                    NSIspTuning::EStage_WPE_DPEI_M),
    std::make_tuple(NSIspTuning::EFeature_Preview_vsdof_bayerbayer,
                    NSIspTuning::EStage_WPE_DPEI_S),
    std::make_tuple(NSIspTuning::EFeature_Preview_vsdof_eis_bayerbayer,
                    NSIspTuning::EStage_WPE_DPEI_S),
    std::make_tuple(NSIspTuning::EFeature_Video_vsdof_bayerbayer,
                    NSIspTuning::EStage_WPE_DPEI_S),
    std::make_tuple(NSIspTuning::EFeature_Video_vsdof_eis_bayerbayer,
                    NSIspTuning::EStage_WPE_DPEI_S)
};

mtk::ispcf::HalIspPluginVsdof::
HalIspPluginVsdof(MINT32 const i4SensorIdx)
  : HalIspPluginBase(i4SensorIdx, &g_select_method, LOG_TAG),
    m_had_hist(false),
    m_had_db(false) {
  m_DbParam = std::make_shared<isp_swtnr_Param>();
  m_logEn = mtk::isphal::GET_PROP("vendor.debug.pluginvsdof.log", 0);
}

std::shared_ptr<mtk::ispcf::IHalIspPlugin>
mtk::ispcf::HalIspPluginVsdofFactory::
createPlugin(int32_t sensor_idx) {
  return std::make_shared<
    mtk::ispcf::HalIspPluginVsdof>(sensor_idx);
}

bool
mtk::ispcf::HalIspPluginVsdof::doImgSysPreProc(
  const mtk_halisp_metaset& control_from_camsys,
  const mtk_halisp_metaset& control_imgsys,
  const mtk::isphal::IspTuningControl& tuning_control,
  const mtk::isphal::IspTuningStatisticsP2& tuning_statistics,
  const mtk::isphal::IspTuningBufferP2& tuning_data,
  std::pair<std::string,
      std::vector<
        std::pair<kISPPLUGIN_BUF_T, mtk::isphal::Buffer>>>* result
  ) {
  return true;
}

bool
mtk::ispcf::HalIspPluginVsdof::doImgSysPostProc(
  const mtk_halisp_metaset& control_from_camsys,
  const mtk_halisp_metaset& control_imgsys,
  const mtk::isphal::IspTuningControl& tuning_control,
  const mtk::isphal::IspTuningStatisticsP2& tuning_statistics,
  const mtk::isphal::IspTuningBufferP2& tuning_data,
  mtk::isphal::v1_0::ExifInfoP2& exif,
  const mtk::isphal::v1_0::IspImgSysControl& imgsys_info) {
  HAL_LLD2_IF(m_logEn, "[%s] +", __FUNCTION__);

  if (tuning_control.stage == NSIspTuning::EStage_TR_FE1_M ||
      tuning_control.stage == NSIspTuning::EStage_TR_FE1_S) {
    auto reg_out = reinterpret_cast<mtk_img_uapi_meta_raw_stats_cfg*>(
    tuning_data.p2_meta_buffer.getVa());

    reg_out->prot.wpe_e1a.CTL_FMT.bits.MSKO_INV = 1;
    reg_out->prot.wpe_e1b.CTL_FMT.bits.MSKO_INV = 1;
    reg_out->prot.wpe_e1c.CTL_FMT.bits.MSKO_INV = 1;

    reg_out->prot.wpe_e1a.PSP_BORDER.bits.PSP_BORDER_COLOR = 1;
    reg_out->prot.wpe_e1a.PSP_BORDER.bits.PSP_BORDER_COLOR_EN = 0;
    reg_out->prot.wpe_e1a.PSP_BORDER2.bits.PSP_BORDER_COLOR2 = 0;
    reg_out->prot.wpe_e1a.PSP_BORDER2.bits.PSP_BORDER_COLOR3 = 0;
    reg_out->prot.wpe_e1a.PSP_BORDER_MAP.bits.PSP_BORDER_COLOR_MAP = 0;
    reg_out->prot.wpe_e1a.PSP_BORDER2_MAP.bits.PSP_BORDER_COLOR2_MAP = 0;
    reg_out->prot.wpe_e1a.PSP_BORDER2_MAP.bits.PSP_BORDER_COLOR3_MAP = 0;

    reg_out->prot.wpe_e1b.PSP_BORDER.bits.PSP_BORDER_COLOR = 1;
    reg_out->prot.wpe_e1b.PSP_BORDER.bits.PSP_BORDER_COLOR_EN = 0;
    reg_out->prot.wpe_e1b.PSP_BORDER2.bits.PSP_BORDER_COLOR2 = 0;
    reg_out->prot.wpe_e1b.PSP_BORDER2.bits.PSP_BORDER_COLOR3 = 0;
    reg_out->prot.wpe_e1b.PSP_BORDER_MAP.bits.PSP_BORDER_COLOR_MAP = 0;
    reg_out->prot.wpe_e1b.PSP_BORDER2_MAP.bits.PSP_BORDER_COLOR2_MAP = 0;
    reg_out->prot.wpe_e1b.PSP_BORDER2_MAP.bits.PSP_BORDER_COLOR3_MAP = 0;

    reg_out->prot.wpe_e1b.PSP_BORDER.bits.PSP_BORDER_COLOR = 1;
    reg_out->prot.wpe_e1b.PSP_BORDER.bits.PSP_BORDER_COLOR_EN = 0;
    reg_out->prot.wpe_e1b.PSP_BORDER2.bits.PSP_BORDER_COLOR2 = 0;
    reg_out->prot.wpe_e1b.PSP_BORDER2.bits.PSP_BORDER_COLOR3 = 0;
    reg_out->prot.wpe_e1b.PSP_BORDER_MAP.bits.PSP_BORDER_COLOR_MAP = 0;
    reg_out->prot.wpe_e1b.PSP_BORDER2_MAP.bits.PSP_BORDER_COLOR2_MAP = 0;
    reg_out->prot.wpe_e1b.PSP_BORDER2_MAP.bits.PSP_BORDER_COLOR3_MAP = 0;
  } else if (tuning_control.stage == NSIspTuning::EStage_WPE_DPEI_M ||
      tuning_control.stage == NSIspTuning::EStage_WPE_DPEI_S) {
    auto reg_out = reinterpret_cast<mtk_img_uapi_meta_raw_stats_cfg*>(
    tuning_data.p2_meta_buffer.getVa());

    reg_out->prot.wpe_e1a.CTL_FMT.bits.MSKO_INV = 1;
    reg_out->prot.wpe_e1b.CTL_FMT.bits.MSKO_INV = 1;
    reg_out->prot.wpe_e1c.CTL_FMT.bits.MSKO_INV = 1;
  }

  HAL_LLD2_IF(m_logEn, "[%s] -", __FUNCTION__);
  return true;
}

