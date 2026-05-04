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
/* MediaTek Inc. (C) 2021. All rights reserved.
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

// metadata helper
#include <public/aaa_hal_common.h>

// For systrace
#include <mtkcam-interfaces/utils/std/Trace.h>
#include <aaa_trace.h>

// v4l2 header
#define LOG_TAG "HalIspPluginAicapture"
#include <isphalimp/utils/Log.h>         // MTKISPHAL_LOGE
#include <isphalimp/utils/ExifSwTag.h>
#include <isphalimp/utils/Properties.h>  // mtk::isphal::GET_PROP
#include <HalIspPluginAicapture.h>

// feature stage
#include <tuning_mapping/cam_idx_struct_ext.h>

// std c++
#include <algorithm>      // std max
#include <memory>         // std make_unique
#include <mutex>          // std mutex
#include <utility>        // std pair
#include <vector>         // std vector
#include <string>         // std string
#include <unordered_set>  // std unordered_set


static mtk::ispcf::HalIspPluginAicaptureFactory pluginFactory;

// specialize the following
// 1. AINR R2Y
// 2. AIHDR apply shading
static std::unordered_set<mtk::ispcf::Tup, mtk::ispcf::tuple_hash>
  g_select_method = {
    std::make_tuple(NSIspTuning::EFeature_Capture_ainr,
                    NSIspTuning::EStage_TR_R2Y,
                    NSIspTuning::ECustomFeature_OFF,
                    NSIspTuning::ESensorFeature_OFF),
    std::make_tuple(NSIspTuning::EFeature_Capture_ainr_single_nr,
                    NSIspTuning::EStage_TR_R2Y,
                    NSIspTuning::ECustomFeature_OFF,
                    NSIspTuning::ESensorFeature_OFF),
    std::make_tuple(NSIspTuning::EFeature_Capture_aishutter1,
                    NSIspTuning::EStage_TR_R2Y,
                    NSIspTuning::ECustomFeature_OFF,
                    NSIspTuning::ESensorFeature_OFF),
    std::make_tuple(NSIspTuning::EFeature_Capture_aihdr,
                    NSIspTuning::EStage_RAW_BeforeDRC,
                    NSIspTuning::ECustomFeature_OFF,
                    NSIspTuning::ESensorFeature_OFF),
    std::make_tuple(NSIspTuning::EFeature_Capture_aihdr_single_nr,
                    NSIspTuning::EStage_RAW_BeforeDRC,
                    NSIspTuning::ECustomFeature_OFF,
                    NSIspTuning::ESensorFeature_OFF),
    std::make_tuple(NSIspTuning::EFeature_Capture_aihdr_single_nr,
                    NSIspTuning::EStage_TR_R2Y,
                    NSIspTuning::ECustomFeature_OFF,
                    NSIspTuning::ESensorFeature_OFF),
    std::make_tuple(NSIspTuning::EFeature_Capture_aishutter2,
                    NSIspTuning::EStage_RAW_BeforeDRC,
                    NSIspTuning::ECustomFeature_OFF,
                    NSIspTuning::ESensorFeature_OFF),
    std::make_tuple(NSIspTuning::EFeature_Capture_aishutter2,
                    NSIspTuning::EStage_TR_R2Y,
                    NSIspTuning::ECustomFeature_OFF,
                    NSIspTuning::ESensorFeature_OFF),
};

mtk::ispcf::HalIspPluginAicapture::
HalIspPluginAicapture(MINT32 const i4SensorIdx)
  : HalIspPluginBase(i4SensorIdx, &g_select_method),
    m_had_hist(false) {
}

std::shared_ptr<mtk::ispcf::IHalIspPlugin>
mtk::ispcf::HalIspPluginAicaptureFactory::
createPlugin(int32_t sensor_idx) {
  return std::make_shared<
    mtk::ispcf::HalIspPluginAicapture>(sensor_idx);
}

bool
mtk::ispcf::HalIspPluginAicapture::doImgSysPreProc(
  const mtk_halisp_metaset& control_from_camsys,
  const mtk_halisp_metaset& control_imgsys,
  const mtk::isphal::IspTuningControl& tuning_control,
  const mtk::isphal::IspTuningStatisticsP2& tuning_statistics,
  const mtk::isphal::IspTuningBufferP2& tuning_data,
  std::pair<std::string,
      std::vector<
        std::pair<kISPPLUGIN_BUF_T, mtk::isphal::Buffer>>>* result
  ) {
  auto meta = control_from_camsys.halMeta;

  MINT64 feature = 0;
  if (!NSCam::IMetadata::getEntry<MINT64>(meta,
              MTK_TUNING_FEATURE_CAPTURE_HINT, feature)) {
    MTKISPHAL_LOGE("cannot parse feature hint");
    return false;
  }

  if (feature == NSIspTuning::EFeature_Capture_ainr ||
      feature == NSIspTuning::EFeature_Capture_ainr_single_nr ||
      feature == NSIspTuning::EFeature_Capture_aishutter1) {
      return doAinrPreProc(control_from_camsys, control_imgsys,
                            tuning_control, tuning_statistics,
                            tuning_data, result);
  }

  if (feature == NSIspTuning::EFeature_Capture_aihdr ||
      feature == NSIspTuning::EFeature_Capture_aihdr_single_nr) {
      return doAihdrPreProc(control_from_camsys, control_imgsys,
                            tuning_control, tuning_statistics,
                            tuning_data, result);
  }

  if (feature == NSIspTuning::EFeature_Capture_aishutter2) {
      return doAishutter2PreProc(
          control_from_camsys, control_imgsys,
          tuning_control, tuning_statistics,
          tuning_data, result);
  }

  MTKISPHAL_LOGE("cannot match feature:%ld", feature);

  return false;
}

bool
mtk::ispcf::HalIspPluginAicapture::doImgSysPostProc(
  const mtk_halisp_metaset& control_from_camsys,
  const mtk_halisp_metaset& control_imgsys,
  const mtk::isphal::IspTuningControl& tuning_control,
  const mtk::isphal::IspTuningStatisticsP2& tuning_statistics,
  const mtk::isphal::IspTuningBufferP2& tuning_data,
  mtk::isphal::v1_0::ExifInfoP2& exif) {
  // input
  auto meta = control_from_camsys.halMeta;

  MINT64 feature = 0;
  if (!NSCam::IMetadata::getEntry<MINT64>(meta,
              MTK_TUNING_FEATURE_CAPTURE_HINT, feature)) {
    MTKISPHAL_LOGE("cannot parse feature hint");
    return false;
  }

  if (feature == NSIspTuning::EFeature_Capture_ainr ||
      feature == NSIspTuning::EFeature_Capture_ainr_single_nr ||
      feature == NSIspTuning::EFeature_Capture_aishutter1) {
      return doAinrPostProc(control_from_camsys, control_imgsys,
                            tuning_control, tuning_statistics,
                            tuning_data);
  }

  if (feature == NSIspTuning::EFeature_Capture_aihdr ||
      feature == NSIspTuning::EFeature_Capture_aihdr_single_nr) {
      return doAihdrPostProc(control_from_camsys, control_imgsys,
                            tuning_control, tuning_statistics,
                            tuning_data);
  }

  if (feature == NSIspTuning::EFeature_Capture_aishutter2) {
      return doAishutter2PostProc(
          control_from_camsys, control_imgsys,
          tuning_control, tuning_statistics,
          tuning_data);
  }

  MTKISPHAL_LOGE("cannot match feature:%ld", feature);

  return false;
}

bool
mtk::ispcf::HalIspPluginAicapture::doAinrPreProc(
  const mtk_halisp_metaset& control_from_camsys,
  const mtk_halisp_metaset& control_imgsys,
  const mtk::isphal::IspTuningControl& tuning_control,
  const mtk::isphal::IspTuningStatisticsP2& tuning_statistics,
  const mtk::isphal::IspTuningBufferP2& tuning_data,
  std::pair<std::string,
    std::vector<std::pair<kISPPLUGIN_BUF_T, mtk::isphal::Buffer>>>* result) {
  auto bits = tuning_data.in_image.first.getBitDepth();

  m_bit_info.enable = false;
  m_bit_info.hlr_bit = (bits == 16) ? 20 : bits;
  m_bit_info.ltm_bit = bits;

  MTKISPHAL_LOGD("%s+, bits=%u", __FUNCTION__, bits);
  if (bits == 12) {
    return true;
  }

  // Combine with customer bit flow
  if ((bits == 14) || (bits == 16)) {
    m_bit_info.enable = true;
    std::pair<kISPPLUGIN_BUF_T, mtk::isphal::Buffer>
      replace_buffer1 = {
        kISPPLUGIN_BIT_INFO,
        mtk::isphal::Buffer((intptr_t)&m_bit_info,
        0, 0, sizeof(mtk::isphal::v1_0::SpecialBitInfo))
      };

    result->second.push_back(replace_buffer1);
  } else {
    MTKISPHAL_LOGE("[%s] do not support %u bits", __FUNCTION__, bits);
    return false;
  }

  return true;
}

bool
mtk::ispcf::HalIspPluginAicapture::doAinrPostProc(
  const mtk_halisp_metaset& control_from_camsys,
  const mtk_halisp_metaset& control_imgsys,
  const mtk::isphal::IspTuningControl& tuning_control,
  const mtk::isphal::IspTuningStatisticsP2& tuning_statistics,
  const mtk::isphal::IspTuningBufferP2& tuning_data) {
  auto bits = tuning_data.in_image.first.getBitDepth();

  MTKISPHAL_LOGD("%s+, bits=%u", __FUNCTION__, bits);
  if (bits < 14) {  // DGN = AE_GAIN
    return true;
  }

  if (bits == 14) {
    // set OBC_OFST to OBC_OFST*4
    auto reg_out = reinterpret_cast<mtk_img_uapi_meta_raw_stats_cfg*>(
                                   tuning_data.p2_meta_buffer.getVa());
    MTKISPHAL_LOGD("%s, before obc ofst(r:%d, gr:%d, gb:%d, b:%d)",
                   __FUNCTION__,
                   reg_out->prot.obc_t1.OBC_OFFSET_R.bits.OBC_OFST_R,
                   reg_out->prot.obc_t1.OBC_OFFSET_GR.bits.OBC_OFST_GR,
                   reg_out->prot.obc_t1.OBC_OFFSET_GB.bits.OBC_OFST_GB,
                   reg_out->prot.obc_t1.OBC_OFFSET_B.bits.OBC_OFST_B);
    reg_out->prot.obc_t1.OBC_OFFSET_R.bits.OBC_OFST_R =
      reg_out->prot.obc_t1.OBC_OFFSET_R.bits.OBC_OFST_R << 2;
    reg_out->prot.obc_t1.OBC_OFFSET_GR.bits.OBC_OFST_GR =
      reg_out->prot.obc_t1.OBC_OFFSET_GR.bits.OBC_OFST_GR << 2;
    reg_out->prot.obc_t1.OBC_OFFSET_GB.bits.OBC_OFST_GB =
      reg_out->prot.obc_t1.OBC_OFFSET_GB.bits.OBC_OFST_GB << 2;
    reg_out->prot.obc_t1.OBC_OFFSET_B.bits.OBC_OFST_B =
      reg_out->prot.obc_t1.OBC_OFFSET_B.bits.OBC_OFST_B << 2;
    MTKISPHAL_LOGD("%s, after obc ofst(r:%d, gr:%d, gb:%d, b:%d)",
                   __FUNCTION__,
                   reg_out->prot.obc_t1.OBC_OFFSET_R.bits.OBC_OFST_R,
                   reg_out->prot.obc_t1.OBC_OFFSET_GR.bits.OBC_OFST_GR,
                   reg_out->prot.obc_t1.OBC_OFFSET_GB.bits.OBC_OFST_GB,
                   reg_out->prot.obc_t1.OBC_OFFSET_B.bits.OBC_OFST_B);
  } else if (bits == 16) {
    // set DGN gain into AE_GAIN/16
    auto reg_out = reinterpret_cast<mtk_img_uapi_meta_raw_stats_cfg*>(
                                   tuning_data.p2_meta_buffer.getVa());
    MTKISPHAL_LOGD("%s, before dgn gain:%d", __FUNCTION__,
                   reg_out->dgn_param.gain);
    reg_out->dgn_param.gain = reg_out->dgn_param.gain >> 4;
    MTKISPHAL_LOGD("%s, after dgn gain:%d", __FUNCTION__,
                   reg_out->dgn_param.gain);
  } else {
    MTKISPHAL_LOGE("[%s] do not support %u bits", __FUNCTION__, bits);
    return false;
  }

  return true;
}

bool
mtk::ispcf::HalIspPluginAicapture::doAihdrPreProc(
  const mtk_halisp_metaset& control_from_camsys,
  const mtk_halisp_metaset& control_imgsys,
  const mtk::isphal::IspTuningControl& tuning_control,
  const mtk::isphal::IspTuningStatisticsP2& tuning_statistics,
  const mtk::isphal::IspTuningBufferP2& tuning_data,
  std::pair<std::string,
    std::vector<std::pair<kISPPLUGIN_BUF_T, mtk::isphal::Buffer>>>* result) {

  auto stage = tuning_control.stage;

  if (stage == NSIspTuning::EStage_TR_R2Y) {
    MTKISPHAL_LOGD("%s stage:%d set ltm tuning buffer", __FUNCTION__, stage);
  } else if (stage == NSIspTuning::EStage_RAW_BeforeDRC) {
    auto meta = control_imgsys.halMeta;
    MINT32 hlr_ratio = 0;

    if (!NSCam::IMetadata::getEntry<MINT32>(meta,
                MTK_ISP_HLR_RATIO, hlr_ratio)) {
      MTKISPHAL_LOGE("cannot parse MTK_ISP_HLR_RATIO");
      return false;
    }

    MTKISPHAL_LOGD("%s stage:%d set hlr ratio:%d",
            __FUNCTION__, stage, hlr_ratio);
  }

  return true;
}

bool
mtk::ispcf::HalIspPluginAicapture::doAihdrPostProc(
  const mtk_halisp_metaset& control_from_camsys,
  const mtk_halisp_metaset& control_imgsys,
  const mtk::isphal::IspTuningControl& tuning_control,
  const mtk::isphal::IspTuningStatisticsP2& tuning_statistics,
  const mtk::isphal::IspTuningBufferP2& tuning_data) {
  auto stage = tuning_control.stage;

  if (stage == NSIspTuning::EStage_RAW_BeforeDRC) {
    // set DGN gain into 256
    auto reg_out = reinterpret_cast<mtk_img_uapi_meta_raw_stats_cfg*>(
                                 tuning_data.p2_meta_buffer.getVa());
    MTKISPHAL_LOGD("%s stage:%d before dgn gain:%d, link_mode:%d",
                 __FUNCTION__, stage, reg_out->dgn_param.gain,
                 reg_out->prot.dgn_t1.DGN_LINK.bits.DGN_LKMODE);
    reg_out->dgn_param.gain = 256;
    reg_out->prot.dgn_t1.DGN_LINK.bits.DGN_LKMODE = 1;
    MTKISPHAL_LOGD("%s stage:%d after dgn gain:%d, link_mode:%d",
                 __FUNCTION__, stage, reg_out->dgn_param.gain,
                 reg_out->prot.dgn_t1.DGN_LINK.bits.DGN_LKMODE);
  }

  return true;
}

bool
mtk::ispcf::HalIspPluginAicapture::doAishutter2PreProc(
  const mtk_halisp_metaset& control_from_camsys,
  const mtk_halisp_metaset& control_imgsys,
  const mtk::isphal::IspTuningControl& tuning_control,
  const mtk::isphal::IspTuningStatisticsP2& tuning_statistics,
  const mtk::isphal::IspTuningBufferP2& tuning_data,
  std::pair<std::string,
    std::vector<std::pair<kISPPLUGIN_BUF_T, mtk::isphal::Buffer>>>* result) {

  auto stage = tuning_control.stage;

  if (stage == NSIspTuning::EStage_TR_R2Y) {
    MTKISPHAL_LOGD("%s stage:%d set ltm tuning buffer", __FUNCTION__, stage);
  } else if (stage == NSIspTuning::EStage_RAW_BeforeDRC) {
    auto meta = control_imgsys.halMeta;
    MINT32 hlr_ratio = 0;

    if (!NSCam::IMetadata::getEntry<MINT32>(meta,
                MTK_ISP_HLR_RATIO, hlr_ratio)) {
      MTKISPHAL_LOGE("cannot parse MTK_ISP_HLR_RATIO");
      return false;
    }

    MTKISPHAL_LOGD("%s stage:%d set hlr ratio:%d",
            __FUNCTION__, stage, hlr_ratio);
  }

  return true;
}

bool
mtk::ispcf::HalIspPluginAicapture::doAishutter2PostProc(
  const mtk_halisp_metaset& control_from_camsys,
  const mtk_halisp_metaset& control_imgsys,
  const mtk::isphal::IspTuningControl& tuning_control,
  const mtk::isphal::IspTuningStatisticsP2& tuning_statistics,
  const mtk::isphal::IspTuningBufferP2& tuning_data) {
  auto stage = tuning_control.stage;

  if (stage == NSIspTuning::EStage_RAW_BeforeDRC) {
    // set DGN gain into 256
    auto reg_out = reinterpret_cast<mtk_img_uapi_meta_raw_stats_cfg*>(
                                 tuning_data.p2_meta_buffer.getVa());
    MTKISPHAL_LOGD("%s stage:%d before dgn gain:%d, link_mode:%d",
                 __FUNCTION__, stage, reg_out->dgn_param.gain,
                 reg_out->prot.dgn_t1.DGN_LINK.bits.DGN_LKMODE);
    reg_out->dgn_param.gain = 256;
    reg_out->prot.dgn_t1.DGN_LINK.bits.DGN_LKMODE = 1;
    MTKISPHAL_LOGD("%s stage:%d after dgn gain:%d, link_mode:%d",
                 __FUNCTION__, stage, reg_out->dgn_param.gain,
                 reg_out->prot.dgn_t1.DGN_LINK.bits.DGN_LKMODE);
  }

  return true;
}
