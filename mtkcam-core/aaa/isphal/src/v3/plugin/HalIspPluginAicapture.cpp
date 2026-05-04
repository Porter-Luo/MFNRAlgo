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
#include <Log_util.h>
#include <isphalimp/utils/ExifSwTag.h>
#include <isphalimp/utils/Properties.h>  // mtk::isphal::GET_PROP
#include <HalIspPluginAicapture.h>
#include <ILscMgr.h>
#include <TransformTableUtil.h>
#include <LscMgrApiStruct.h>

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
                    NSIspTuning::EStage_TR_R2Y),
    std::make_tuple(NSIspTuning::EFeature_Capture_ainr,
                    NSIspTuning::EStage_BSSYUV_PRE),
    std::make_tuple(NSIspTuning::EFeature_Capture_ainr,
                    NSIspTuning::EStage_BSSYUV_PRE_TNC),
    std::make_tuple(NSIspTuning::EFeature_Capture_ainr,
                    NSIspTuning::EStage_REFYUV_PRE),
    std::make_tuple(NSIspTuning::EFeature_Capture_ainr_single_nr,
                    NSIspTuning::EStage_TR_R2Y),
    std::make_tuple(NSIspTuning::EFeature_Capture_ainr_single_nr,
                    NSIspTuning::EStage_BSSYUV_PRE),
    std::make_tuple(NSIspTuning::EFeature_Capture_ainr_single_nr,
                    NSIspTuning::EStage_BSSYUV_PRE_TNC),
    std::make_tuple(NSIspTuning::EFeature_Capture_ainr_single_nr,
                    NSIspTuning::EStage_REFYUV_PRE),
    std::make_tuple(NSIspTuning::EFeature_Capture_aishutter1,
                    NSIspTuning::EStage_TR_R2Y),
    std::make_tuple(NSIspTuning::EFeature_Capture_aihdr_ne,
                    NSIspTuning::EStage_BSSYUV_PRE),
    std::make_tuple(NSIspTuning::EFeature_Capture_aihdr_ne_aifr,
                    NSIspTuning::EStage_BSSYUV_PRE),
    std::make_tuple(NSIspTuning::EFeature_Capture_aihdr_se,
                    NSIspTuning::EStage_BSSYUV_PRE),
    std::make_tuple(NSIspTuning::EFeature_Capture_aihdr_se_aifr,
                    NSIspTuning::EStage_BSSYUV_PRE),
    std::make_tuple(NSIspTuning::EFeature_Capture_aihdr_single_nr,
                    NSIspTuning::EStage_BSSYUV_PRE),
    std::make_tuple(NSIspTuning::EFeature_Capture_aihdr_ne,
                    NSIspTuning::EStage_BSSYUV_PRE_TNC),
    std::make_tuple(NSIspTuning::EFeature_Capture_aihdr_ne_aifr,
                    NSIspTuning::EStage_BSSYUV_PRE_TNC),
    std::make_tuple(NSIspTuning::EFeature_Capture_aihdr_se,
                    NSIspTuning::EStage_BSSYUV_PRE_TNC),
    std::make_tuple(NSIspTuning::EFeature_Capture_aihdr_se_aifr,
                    NSIspTuning::EStage_BSSYUV_PRE_TNC),
    std::make_tuple(NSIspTuning::EFeature_Capture_aihdr_single_nr,
                    NSIspTuning::EStage_BSSYUV_PRE_TNC),
    std::make_tuple(NSIspTuning::EFeature_Capture_aihdr_ne,
                    NSIspTuning::EStage_REFYUV_PRE),
    std::make_tuple(NSIspTuning::EFeature_Capture_aihdr_ne_aifr,
                    NSIspTuning::EStage_REFYUV_PRE),
    std::make_tuple(NSIspTuning::EFeature_Capture_aihdr_se,
                    NSIspTuning::EStage_REFYUV_PRE),
    std::make_tuple(NSIspTuning::EFeature_Capture_aihdr_se_aifr,
                    NSIspTuning::EStage_REFYUV_PRE),
    std::make_tuple(NSIspTuning::EFeature_Capture_aihdr_single_nr,
                    NSIspTuning::EStage_REFYUV_PRE),
    std::make_tuple(NSIspTuning::EFeature_Capture_aihdr_ne,
                    NSIspTuning::EStage_RAW_BEFOREDRC),
    std::make_tuple(NSIspTuning::EFeature_Capture_aihdr_ne_aifr,
                    NSIspTuning::EStage_RAW_BEFOREDRC),
    std::make_tuple(NSIspTuning::EFeature_Capture_aihdr_se,
                    NSIspTuning::EStage_RAW_BEFOREDRC),
    std::make_tuple(NSIspTuning::EFeature_Capture_aihdr_se_aifr,
                    NSIspTuning::EStage_RAW_BEFOREDRC),
    std::make_tuple(NSIspTuning::EFeature_Capture_aihdr_single_nr,
                    NSIspTuning::EStage_RAW_BEFOREDRC),
    std::make_tuple(NSIspTuning::EFeature_Capture_aihdr_ne,
                    NSIspTuning::EStage_TR_R2Y),
    std::make_tuple(NSIspTuning::EFeature_Capture_aihdr_ne_aifr,
                    NSIspTuning::EStage_TR_R2Y),
    std::make_tuple(NSIspTuning::EFeature_Capture_aihdr_se,
                    NSIspTuning::EStage_TR_R2Y),
    std::make_tuple(NSIspTuning::EFeature_Capture_aihdr_se_aifr,
                    NSIspTuning::EStage_TR_R2Y),
    std::make_tuple(NSIspTuning::EFeature_Capture_aihdr_single_nr,
                    NSIspTuning::EStage_TR_R2Y),
    std::make_tuple(NSIspTuning::EFeature_Capture_aimotion_unblur_hdr,
                    NSIspTuning::EStage_RAW_BEFOREDRC),
    std::make_tuple(NSIspTuning::EFeature_Capture_aimotion_unblur_hdr,
                    NSIspTuning::EStage_TR_R2Y),
    std::make_tuple(NSIspTuning::EFeature_Capture_aimotion_unblur_hdr_aifr,
                    NSIspTuning::EStage_RAW_BEFOREDRC),
    std::make_tuple(NSIspTuning::EFeature_Capture_aimotion_unblur_hdr_aifr,
                    NSIspTuning::EStage_TR_R2Y),
    std::make_tuple(NSIspTuning::EFeature_Capture_aimotion_unblur_ldr,
                    NSIspTuning::EStage_RAW_BEFOREDRC),
    std::make_tuple(NSIspTuning::EFeature_Capture_aimotion_unblur_ldr,
                    NSIspTuning::EStage_TR_R2Y),
    std::make_tuple(NSIspTuning::EFeature_Capture_aimotion_unblur_ldr_aifr,
                    NSIspTuning::EStage_RAW_BEFOREDRC),
    std::make_tuple(NSIspTuning::EFeature_Capture_aimotion_unblur_ldr_aifr,
                    NSIspTuning::EStage_TR_R2Y),
};

mtk::ispcf::HalIspPluginAicapture::
HalIspPluginAicapture(MINT32 const i4SensorIdx)
  : HalIspPluginBase(i4SensorIdx, &g_select_method, LOG_TAG),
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
    HAL_LLE1("cannot parse feature hint");
    return false;
  }

  if (feature == NSIspTuning::EFeature_Capture_ainr ||
      feature == NSIspTuning::EFeature_Capture_ainr_single_nr ||
      feature == NSIspTuning::EFeature_Capture_aishutter1) {
      return doAinrPreProc(control_from_camsys, control_imgsys,
                            tuning_control, tuning_statistics,
                            tuning_data, result);
  }

  if (feature == NSIspTuning::EFeature_Capture_aihdr_ne ||
      feature == NSIspTuning::EFeature_Capture_aihdr_se ||
      feature == NSIspTuning::EFeature_Capture_aihdr_ne_aifr ||
      feature == NSIspTuning::EFeature_Capture_aihdr_se_aifr ||
      feature == NSIspTuning::EFeature_Capture_aihdr_single_nr) {
      return doAihdrPreProc(control_from_camsys, control_imgsys,
                            tuning_control, tuning_statistics,
                            tuning_data, result);
  }

  if (feature == NSIspTuning::EFeature_Capture_aimotion_unblur_hdr ||
      feature == NSIspTuning::EFeature_Capture_aimotion_unblur_hdr_aifr) {
      return doAIMUBHDRPreProc(
          control_from_camsys, control_imgsys,
          tuning_control, tuning_statistics,
          tuning_data, result);
  }

  if (feature == NSIspTuning::EFeature_Capture_aimotion_unblur_ldr ||
      feature == NSIspTuning::EFeature_Capture_aimotion_unblur_ldr_aifr) {
      return doAIMUBLDRPreProc(
          control_from_camsys, control_imgsys,
          tuning_control, tuning_statistics,
          tuning_data, result);
  }

  HAL_LLE1("cannot match feature:%ld", feature);

  return false;
}

bool
mtk::ispcf::HalIspPluginAicapture::doImgSysPostProc(
  const mtk_halisp_metaset& control_from_camsys,
  const mtk_halisp_metaset& control_imgsys,
  const mtk::isphal::IspTuningControl& tuning_control,
  const mtk::isphal::IspTuningStatisticsP2& tuning_statistics,
  const mtk::isphal::IspTuningBufferP2& tuning_data,
  mtk::isphal::v1_0::ExifInfoP2& exif,
  const mtk::isphal::v1_0::IspImgSysControl& imgsys_info) {
  // input
  auto meta = control_from_camsys.halMeta;

  MINT64 feature = 0;
  if (!NSCam::IMetadata::getEntry<MINT64>(meta,
              MTK_TUNING_FEATURE_CAPTURE_HINT, feature)) {
    HAL_LLE1("cannot parse feature hint");
    return false;
  }

  doAICapLscPostProc(control_from_camsys, control_imgsys,
                     tuning_control, tuning_statistics,
                     tuning_data, imgsys_info);

  if (feature == NSIspTuning::EFeature_Capture_ainr ||
      feature == NSIspTuning::EFeature_Capture_ainr_single_nr ||
      feature == NSIspTuning::EFeature_Capture_aishutter1) {
      return doAinrPostProc(control_from_camsys, control_imgsys,
                            tuning_control, tuning_statistics,
                            tuning_data);
  }

  if (feature == NSIspTuning::EFeature_Capture_aihdr_ne ||
      feature == NSIspTuning::EFeature_Capture_aihdr_se ||
      feature == NSIspTuning::EFeature_Capture_aihdr_ne_aifr ||
      feature == NSIspTuning::EFeature_Capture_aihdr_se_aifr ||
      feature == NSIspTuning::EFeature_Capture_aihdr_single_nr) {
      return doAihdrPostProc(control_from_camsys, control_imgsys,
                            tuning_control, tuning_statistics,
                            tuning_data);
  }

  if (feature == NSIspTuning::EFeature_Capture_aimotion_unblur_hdr ||
      feature == NSIspTuning::EFeature_Capture_aimotion_unblur_hdr_aifr) {
      return doAIMUBHDRPostProc(
          control_from_camsys, control_imgsys,
          tuning_control, tuning_statistics,
          tuning_data);
  }

  if (feature == NSIspTuning::EFeature_Capture_aimotion_unblur_ldr ||
      feature == NSIspTuning::EFeature_Capture_aimotion_unblur_ldr_aifr) {
      return doAIMUBLDRPostProc(
          control_from_camsys, control_imgsys,
          tuning_control, tuning_statistics,
          tuning_data);
  }

  HAL_LLE1("cannot match feature:%ld", feature);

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
  auto stage = tuning_control.stage;

  m_bit_info.enable = false;
  m_bit_info.hlr_bit = (bits == 16) ? 20 : bits;
  m_bit_info.ltm_bit = (bits == 16) ? 15 : bits;

  HAL_LLD1("+, bits=%lu", bits);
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
    HAL_LLE1("do not support %lu bits", bits);
    return false;
  }

  if (stage == NSIspTuning::EStage_TR_R2Y) {
    auto camsys_meta = control_from_camsys.halMeta;
    NSCam::IMetadata::Memory awb_buffer;
    HALISP_ASSERT(NSCam::IMetadata::getEntry<NSCam::IMetadata::Memory>(
        camsys_meta, MTK_ISP_AWB_GAIN, awb_buffer),
        "cannot parse MTK_ISP_AWB_GAIN");
    HALISP_ASSERT((awb_buffer.size() == sizeof(mtk::isphal::UserSettingAwb)),
                  "awb_buffer size mismatch. input:%zu, expected:%zu",
                  awb_buffer.size(), sizeof(mtk::isphal::UserSettingAwb));

    const_cast<mtk::isphal::IspTuningStatisticsP2*>(&tuning_statistics)->
        reserved[mtk::isphal::kISPExtBif_AwbSetting] =
            mtk::isphal::Buffer((intptr_t)(awb_buffer.array()),
                0, 0, awb_buffer.size());
    HAL_LLD1("stage:%d set awb gain", stage);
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
  auto stage = tuning_control.stage;

  if (stage == NSIspTuning::EStage_BSSYUV_PRE) {
    auto reg_out = reinterpret_cast<mtk_img_uapi_meta_raw_stats_cfg*>(
                                 tuning_data.p2_meta_buffer.getVa());

    // Store CNR、SNR、EE setting
    m_meta_buffer.prot.cnr_d1 = reg_out->prot.cnr_d1;
    m_meta_buffer.prot.cnr_d1_param = reg_out->prot.cnr_d1_param;
    m_meta_buffer.prot.snr_d1 = reg_out->prot.snr_d1;
    m_meta_buffer.prot.snr_d1_param = reg_out->prot.snr_d1_param;
    m_meta_buffer.prot.ee_d1 = reg_out->prot.ee_d1;

    m_had_hist = true;
  } else if (stage == NSIspTuning::EStage_BSSYUV_PRE_TNC) {
    auto reg_out = reinterpret_cast<mtk_img_uapi_meta_raw_stats_cfg*>(
                                 tuning_data.p2_meta_buffer.getVa());

    // Store TNC setting
    m_meta_buffer.prot.tnc_d1 = reg_out->prot.tnc_d1;
    m_meta_buffer.prot.tnc_d1_param = reg_out->prot.tnc_d1_param;
  } else if (stage == NSIspTuning::EStage_REFYUV_PRE) {
    auto reg_out = reinterpret_cast<mtk_img_uapi_meta_raw_stats_cfg*>(
                                 tuning_data.p2_meta_buffer.getVa());
    // Load CNR、SNR、EE、TNC setting
    reg_out->prot.cnr_d1 = m_meta_buffer.prot.cnr_d1;
    reg_out->prot.cnr_d1_param = m_meta_buffer.prot.cnr_d1_param;
    reg_out->prot.snr_d1 = m_meta_buffer.prot.snr_d1;
    reg_out->prot.snr_d1_param = m_meta_buffer.prot.snr_d1_param;
    reg_out->prot.ee_d1 = m_meta_buffer.prot.ee_d1;
    reg_out->prot.tnc_d1 = m_meta_buffer.prot.tnc_d1;
    reg_out->prot.tnc_d1_param = m_meta_buffer.prot.tnc_d1_param;
  }

  HAL_LLD1("+, bits=%lu", bits);
  if (bits < 14) {  // DGN = AE_GAIN
    return true;
  }

  if (bits == 14) {
    // set OBC_OFST to OBC_OFST*4
    auto reg_out = reinterpret_cast<mtk_img_uapi_meta_raw_stats_cfg*>(
                                   tuning_data.p2_meta_buffer.getVa());
    HAL_LLD1("before obc ofst(r:%d, gr:%d, gb:%d, b:%d)",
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
    HAL_LLD1("after obc ofst(r:%d, gr:%d, gb:%d, b:%d)",
              reg_out->prot.obc_t1.OBC_OFFSET_R.bits.OBC_OFST_R,
              reg_out->prot.obc_t1.OBC_OFFSET_GR.bits.OBC_OFST_GR,
              reg_out->prot.obc_t1.OBC_OFFSET_GB.bits.OBC_OFST_GB,
              reg_out->prot.obc_t1.OBC_OFFSET_B.bits.OBC_OFST_B);
  } else if (bits == 16) {
    // set DGN gain into AE_GAIN/32
    auto reg_out = reinterpret_cast<mtk_img_uapi_meta_raw_stats_cfg*>(
                                   tuning_data.p2_meta_buffer.getVa());
    HAL_LLD1("before dgn gain:%d", reg_out->dgn_param.gain);
    reg_out->dgn_param.gain = reg_out->dgn_param.gain >> 5;
    HAL_LLD1("after dgn gain:%d", reg_out->dgn_param.gain);
  } else {
    HAL_LLE1("do not support %lu bits", bits);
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
    HAL_LLD1("stage:%d set ltm tuning buffer", stage);
  } else if (stage == NSIspTuning::EStage_RAW_BEFOREDRC) {
    auto meta = control_imgsys.halMeta;
    MINT32 hlr_ratio = 0;

    if (!NSCam::IMetadata::getEntry<MINT32>(meta,
                MTK_ISP_HLR_RATIO, hlr_ratio)) {
      HAL_LLE1("cannot parse MTK_ISP_HLR_RATIO");
      return false;
    }

    HAL_LLD1("stage:%d set hlr ratio:%d", stage, hlr_ratio);

    auto camsys_meta = control_from_camsys.halMeta;
    NSCam::IMetadata::Memory awb_buffer;
    HALISP_ASSERT(NSCam::IMetadata::getEntry<NSCam::IMetadata::Memory>(
        camsys_meta, MTK_ISP_AWB_GAIN, awb_buffer),
        "cannot parse MTK_ISP_AWB_GAIN");
    HALISP_ASSERT((awb_buffer.size() == sizeof(mtk::isphal::UserSettingAwb)),
                  "awb_buffer size mismatch. input:%zu, expected:%zu",
                  awb_buffer.size(), sizeof(mtk::isphal::UserSettingAwb));

    const_cast<mtk::isphal::IspTuningStatisticsP2*>(&tuning_statistics)->
        reserved[mtk::isphal::kISPExtBif_AwbSetting] =
            mtk::isphal::Buffer((intptr_t)(awb_buffer.array()),
                0, 0, awb_buffer.size());
    HAL_LLD1("stage:%d set awb gain", stage);
  }

  return true;
}

bool mtk::ispcf::HalIspPluginAicapture::doAICapLscPostProc(
    const mtk_halisp_metaset& control_from_camsys,
    const mtk_halisp_metaset& control_imgsys,
    const mtk::isphal::IspTuningControl& tuning_control,
    const mtk::isphal::IspTuningStatisticsP2& tuning_statistics,
    const mtk::isphal::IspTuningBufferP2& tuning_data,
    const mtk::isphal::v1_0::IspImgSysControl& imgsys_info) {
  auto reg_out = reinterpret_cast<mtk_img_uapi_meta_raw_stats_cfg*>(
                                 tuning_data.p2_meta_buffer.getVa());
  auto AiTsfInput = (tuning_statistics.reserved.count(
                        isphal::kISPExtBif_IN_AI_CAPTURE_TSF_INFO))
                        ? reinterpret_cast<const isphal::AiCaptureTsfInfo*>(
                              tuning_statistics.reserved
                                  .at(isphal::kISPExtBif_IN_AI_CAPTURE_TSF_INFO)
                                  .getVa())
                        : nullptr;
  auto p2FdInfo = (tuning_statistics.reserved.count(
                      isphal::kISPExtBif_IN_P2_PRECISE_FD_INFO))
                      ? reinterpret_cast<void*>(
                            tuning_statistics.reserved
                                .at(isphal::kISPExtBif_IN_P2_PRECISE_FD_INFO)
                                .getVa())
                      : nullptr;

  if (!AiTsfInput) {
    return true;
  }

  auto pLsc = ILscMgr::createInstance(m_sensor_idx, isphal::kLSC_AICAPTURE);
  if (!pLsc) {
    return true;
  }
  auto meta = control_from_camsys.halMeta;
  MINT64 feature = 0;
  if (!NSCam::IMetadata::getEntry<MINT64>(meta,
              MTK_TUNING_FEATURE_CAPTURE_HINT, feature)) {
    HAL_LLE1("cannot parse feature hint");
    return false;
  }

  auto stage = tuning_control.stage;
  uint32_t bitDepth = 16;
  if ((feature == NSIspTuning::EFeature_Capture_ainr ||
      feature == NSIspTuning::EFeature_Capture_ainr_single_nr ||
      feature == NSIspTuning::EFeature_Capture_aishutter1) &&
      stage == NSIspTuning::EStage_TR_R2Y) {
    bitDepth = 15;
  }
  auto ret = pLsc->initWithLscTuningProvider();
  if (!ret) {
    HAL_LLE1("fail to read init info");
    return false;
  }
  LSC_CONFIG_INFO_T configInfo = {
    .mapping_info = imgsys_info.rMapping_Info,
    .ishighFrameRate = false,
    .isAovEnable = false,
    .eisMargin = 0,
    .isRgbwEn = false,
    .bitDepth = bitDepth};
  pLsc->config(configInfo);
  SENSOR_SCENARIO_ID_ENUM sensorMode =
      static_cast<SENSOR_SCENARIO_ID_ENUM>(
          imgsys_info.rMapping_Info.eSensorMode);
  pLsc->setSensorMode(sensorMode);
  LSC_PARAM_INFO_T paramInfo = {
    .seamlessSensorMode = sensorMode,
    .fglscOnOff = true,
    .gyroValue = {},
    .fglockLsc = false,
    .request_id = 0,
    .fgSeamlessCap = false,
    .fgfdEnable = p2FdInfo ? true : false,
    .pFaces = p2FdInfo};
  pLsc->setParam(paramInfo);
  TSF_INPUT_INFO_T tsfInput = {
    .eCmd = E_TSF_CMD_HQC,
    .out_tsfso_r1.ptr = reinterpret_cast<uint8_t*>(AiTsfInput->ptsfso_r1),
    .out_tsfso_r2.ptr = reinterpret_cast<uint8_t*>(AiTsfInput->ptsfso_r2),
    .out_tsfso_r1.size  = AiTsfInput->tsfso_r1_size,
    .out_tsfso_r2.size  = AiTsfInput->tsfso_r2_size,
    .mapping_info = imgsys_info.rMapping_Info,
    .is_sw_tsfs = true
  };
  tsfInput.rTsf3AInfo.m_FLASH_ON =
      (imgsys_info.rMapping_Info.eFlash != EFlash_No) ? true : false;

  NSCam::IMetadata::Memory afOutput;
  if (!NSCam::IMetadata::getEntry<NSCam::IMetadata::Memory>(
        control_from_camsys.halMeta,
        MTK_3A_AF_PERFRAME_RESULT, afOutput)) {
    HAL_LLE1("cannot get AF_PERFRAME_RESULT");
  } else {
    auto afInfo =
    reinterpret_cast<const mtk::hal3a::mtk_hal3a_af_info *>(
        afOutput.array());
    if (afInfo) {
      tsfInput.rTsf3AInfo.m_CurFocusPos = afInfo->ref_cur_dac;
      tsfInput.rTsf3AInfo.m_FocusMacro = afInfo->dac_macro;
      tsfInput.rTsf3AInfo.m_FocusInf = afInfo->dac_inf;
    }
  }
  NSCam::IMetadata::Memory aeOutput;
  if (!NSCam::IMetadata::getEntry<NSCam::IMetadata::Memory>(
        control_from_camsys.halMeta,
        MTK_3A_AE_PERFRAME_RESULT, aeOutput)) {
    HAL_LLE1("cannot get AE_PERFRAME_RESULT");
  } else {
    auto aeInfo =
    reinterpret_cast<const mtk::hal3a::mtk_hal3a_ae_info *>(
        aeOutput.array());
    if (aeInfo) {
      tsfInput.rTsf3AInfo.m_i4LV = aeInfo->ae_lv_x10;
    }
  }
  pLsc->update(tsfInput);
  HAL_LLD1("tsfso_r1:%p, tsfso_r2:%p, focus_pos:%d, focus_macro:%d, "
           "focus_inf:%d, LV:%d, pfaces*%p)",
            tsfInput.out_tsfso_r1.ptr, tsfInput.out_tsfso_r2.ptr,
            tsfInput.rTsf3AInfo.m_CurFocusPos,
            tsfInput.rTsf3AInfo.m_FocusMacro,
            tsfInput.rTsf3AInfo.m_FocusInf,
            tsfInput.rTsf3AInfo.m_i4LV,
            p2FdInfo);
  std::vector<uint8_t> output;
  pLsc->getResult(&output);
  auto outputInfo = reinterpret_cast<lsc_output_info*>(output.data());
  std::array<uint8_t, MTK_IMG_LSCI_TABLE_SIZE> outputTbl = {};
  pLsc->updateTsfPlus(
    AiTsfInput->ptsfso_r1,
    reinterpret_cast<uint32_t*>(outputInfo->lsc_param_cap.table),
    reinterpret_cast<uint32_t*>(outputTbl.data()));
  void* dst = memcpy(reg_out->prot.lsc_param.table,
         outputTbl.data(), MTK_IMG_LSCI_TABLE_SIZE);
  INdd* ndd = INdd::getInstance();
  if (ndd && ndd->is_enable_ndd()) {
    // dump lsc buffer
    NSCam::TuningUtils::eModule e_dump_module =
        NSCam::TuningUtils::eModule::kLSC;
    int dumpSize = sizeof(ILscTable::Config) + sizeof(ILscTable::RsvdData) +
                   MTK_IMG_LSCI_TABLE_SIZE;
    vector<uint8_t> nddTbl;
    nddTbl.resize(dumpSize);

    ILscTable::Config cfg =
        makeConfig(reg_out->sensor_param.tg_width,
                   reg_out->sensor_param.tg_height,
                   17, 17);
    ILscTable::RsvdData rsv(32);
    dst = memcpy(nddTbl.data(), &cfg, sizeof(ILscTable::Config));
    dst = ::memcpy(nddTbl.data() + sizeof(ILscTable::Config), &rsv,
             sizeof(ILscTable::RsvdData));
    dst = ::memcpy(nddTbl.data() + sizeof(ILscTable::Config) +
                 sizeof(ILscTable::RsvdData),
                 reg_out->prot.lsc_param.table, MTK_IMG_LSCI_TABLE_SIZE);
    isphal::v1_0::NddInfo nddInfo = imgsys_info.rNdd_info;
    ndd->submit_request(nddInfo.ndd_category, e_dump_module,
                        nddInfo.ndd_data, nddTbl.data(), dumpSize);
  }
  pLsc->uninit();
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

  if (stage == NSIspTuning::EStage_RAW_BEFOREDRC) {
    // set DGN gain into 256
    auto reg_out = reinterpret_cast<mtk_img_uapi_meta_raw_stats_cfg*>(
                                 tuning_data.p2_meta_buffer.getVa());
    HAL_LLD1("stage:%d before dgn gain:%d, link_mode:%d",
              stage, reg_out->dgn_param.gain,
              reg_out->prot.dgn_t1.DGN_LINK.bits.DGN_LKMODE);
    reg_out->dgn_param.gain = 256;
    reg_out->prot.dgn_t1.DGN_LINK.bits.DGN_LKMODE = 1;
    HAL_LLD1("stage:%d after dgn gain:%d, link_mode:%d",
              stage, reg_out->dgn_param.gain,
              reg_out->prot.dgn_t1.DGN_LINK.bits.DGN_LKMODE);
  } else if (stage == NSIspTuning::EStage_BSSYUV_PRE) {
    // overwrite ccm_cfc_en to 0
    auto reg_out = reinterpret_cast<mtk_img_uapi_meta_raw_stats_cfg*>(
                                 tuning_data.p2_meta_buffer.getVa());
    reg_out->prot.ccm_t1_param.ccm_cfc_en = 0;

    // Store CNR、SNR、EE setting
    m_meta_buffer.prot.cnr_d1 = reg_out->prot.cnr_d1;
    m_meta_buffer.prot.cnr_d1_param = reg_out->prot.cnr_d1_param;
    m_meta_buffer.prot.snr_d1 = reg_out->prot.snr_d1;
    m_meta_buffer.prot.snr_d1_param = reg_out->prot.snr_d1_param;
    m_meta_buffer.prot.ee_d1 = reg_out->prot.ee_d1;
  } else if (stage == NSIspTuning::EStage_BSSYUV_PRE_TNC) {
    auto reg_out = reinterpret_cast<mtk_img_uapi_meta_raw_stats_cfg*>(
                                 tuning_data.p2_meta_buffer.getVa());

    // Store TNC setting
    m_meta_buffer.prot.tnc_d1 = reg_out->prot.tnc_d1;
    m_meta_buffer.prot.tnc_d1_param = reg_out->prot.tnc_d1_param;
  } else if (stage == NSIspTuning::EStage_REFYUV_PRE) {
    // overwrite ccm_cfc_en to 0
    auto reg_out = reinterpret_cast<mtk_img_uapi_meta_raw_stats_cfg*>(
                                 tuning_data.p2_meta_buffer.getVa());
    // Load CNR、SNR、EE、TNC setting
    reg_out->prot.cnr_d1 = m_meta_buffer.prot.cnr_d1;
    reg_out->prot.cnr_d1_param = m_meta_buffer.prot.cnr_d1_param;
    reg_out->prot.snr_d1 = m_meta_buffer.prot.snr_d1;
    reg_out->prot.snr_d1_param = m_meta_buffer.prot.snr_d1_param;
    reg_out->prot.ee_d1 = m_meta_buffer.prot.ee_d1;
    reg_out->prot.tnc_d1 = m_meta_buffer.prot.tnc_d1;
    reg_out->prot.tnc_d1_param = m_meta_buffer.prot.tnc_d1_param;

    reg_out->prot.ccm_t1_param.ccm_cfc_en = 0;
  }

  return true;
}

bool
mtk::ispcf::HalIspPluginAicapture::doAIMUBHDRPreProc(
  const mtk_halisp_metaset& control_from_camsys,
  const mtk_halisp_metaset& control_imgsys,
  const mtk::isphal::IspTuningControl& tuning_control,
  const mtk::isphal::IspTuningStatisticsP2& tuning_statistics,
  const mtk::isphal::IspTuningBufferP2& tuning_data,
  std::pair<std::string,
    std::vector<std::pair<kISPPLUGIN_BUF_T, mtk::isphal::Buffer>>>* result) {
  bool ret = true;
  auto stage = tuning_control.stage;

  if (stage == NSIspTuning::EStage_TR_R2Y) {
    HAL_LLD1("stage:%d set ltm tuning buffer", stage);
  } else if (stage == NSIspTuning::EStage_RAW_BEFOREDRC) {
    auto bits = tuning_data.in_image.first.getBitDepth();

    m_bit_info.enable = true;
    m_bit_info.hlr_bit = 20;
    m_bit_info.ltm_bit = bits;
    MTKISPHAL_LOGD("%s+, hlr_bit=%u ltm_bit=%u", __FUNCTION__,
        m_bit_info.hlr_bit, m_bit_info.ltm_bit);

    std::pair<kISPPLUGIN_BUF_T, mtk::isphal::Buffer>
        replace_buffer1 = {
            kISPPLUGIN_BIT_INFO,
            mtk::isphal::Buffer((intptr_t)&m_bit_info,
            0, 0, sizeof(mtk::isphal::v1_0::SpecialBitInfo))
    };
    result->second.push_back(replace_buffer1);

    auto imgsys_meta = control_imgsys.halMeta;
    MINT32 hlr_ratio = 0;
    if (!NSCam::IMetadata::getEntry<MINT32>(
        imgsys_meta, MTK_ISP_HLR_RATIO, hlr_ratio)) {
      HAL_LLE1("cannot parse MTK_ISP_HLR_RATIO");
      ret = false;
    } else {
      HAL_LLD1("stage:%d set hlr ratio:%d", stage, hlr_ratio);
    }

    auto camsys_meta = control_from_camsys.halMeta;
    NSCam::IMetadata::Memory awb_buffer;
    if (!NSCam::IMetadata::getEntry<NSCam::IMetadata::Memory>(
        camsys_meta, MTK_ISP_AWB_GAIN, awb_buffer)) {
      HAL_LLE1("cannot parse MTK_ISP_AWB_GAIN");
      ret = false;
    } else if (awb_buffer.size() != sizeof(mtk::isphal::UserSettingAwb)) {
      HAL_LLE1("awb_buffer size mismatch. input:%zu, expected:%zu",
          awb_buffer.size(), sizeof(mtk::isphal::UserSettingAwb));
      ret = false;
    } else {
      const_cast<mtk::isphal::IspTuningStatisticsP2*>(&tuning_statistics)->
          reserved[mtk::isphal::kISPExtBif_AwbSetting] =
              mtk::isphal::Buffer((intptr_t)(awb_buffer.array()),
                  0, 0, awb_buffer.size());
      HAL_LLD1("stage:%d set awb gain", stage);
    }
  }

  return ret;
}

bool
mtk::ispcf::HalIspPluginAicapture::doAIMUBHDRPostProc(
  const mtk_halisp_metaset& control_from_camsys,
  const mtk_halisp_metaset& control_imgsys,
  const mtk::isphal::IspTuningControl& tuning_control,
  const mtk::isphal::IspTuningStatisticsP2& tuning_statistics,
  const mtk::isphal::IspTuningBufferP2& tuning_data) {
  auto stage = tuning_control.stage;

  if (stage == NSIspTuning::EStage_RAW_BEFOREDRC) {
    // set DGN gain into 256
    auto reg_out = reinterpret_cast<mtk_img_uapi_meta_raw_stats_cfg*>(
                                 tuning_data.p2_meta_buffer.getVa());
    HAL_LLD1("stage:%d before dgn gain:%d, link_mode:%d",
              stage, reg_out->dgn_param.gain,
              reg_out->prot.dgn_t1.DGN_LINK.bits.DGN_LKMODE);

    auto meta = control_imgsys.halMeta;
    MINT32 dgn_gain = 256;
    NSCam::IMetadata::getEntry<MINT32>(meta, MTK_ISP_DGN_GAIN, dgn_gain);
    reg_out->dgn_param.gain = dgn_gain;

    reg_out->prot.dgn_t1.DGN_LINK.bits.DGN_LKMODE = 0;
    HAL_LLD1("stage:%d after dgn gain:%d, link_mode:%d",
              stage, reg_out->dgn_param.gain,
              reg_out->prot.dgn_t1.DGN_LINK.bits.DGN_LKMODE);
  }

  return true;
}

bool
mtk::ispcf::HalIspPluginAicapture::doAIMUBLDRPreProc(
  const mtk_halisp_metaset& control_from_camsys,
  const mtk_halisp_metaset& control_imgsys,
  const mtk::isphal::IspTuningControl& tuning_control,
  const mtk::isphal::IspTuningStatisticsP2& tuning_statistics,
  const mtk::isphal::IspTuningBufferP2& tuning_data,
  std::pair<std::string,
    std::vector<std::pair<kISPPLUGIN_BUF_T, mtk::isphal::Buffer>>>* result) {
  bool ret = true;
  auto stage = tuning_control.stage;

  if (stage == NSIspTuning::EStage_TR_R2Y) {
    auto bits = tuning_data.in_image.first.getBitDepth();

    m_bit_info.enable = true;
    m_bit_info.hlr_bit = 20;
    m_bit_info.ltm_bit = 15;
    MTKISPHAL_LOGD("%s+, hlr_bit=%u ltm_bit=%u", __FUNCTION__,
        m_bit_info.hlr_bit, m_bit_info.ltm_bit);

    std::pair<kISPPLUGIN_BUF_T, mtk::isphal::Buffer>
        replace_buffer1 = {
            kISPPLUGIN_BIT_INFO,
            mtk::isphal::Buffer((intptr_t)&m_bit_info,
            0, 0, sizeof(mtk::isphal::v1_0::SpecialBitInfo))
        };
    result->second.push_back(replace_buffer1);

    auto camsys_meta = control_from_camsys.halMeta;
    NSCam::IMetadata::Memory awb_buffer;
    if (!NSCam::IMetadata::getEntry<NSCam::IMetadata::Memory>(
        camsys_meta, MTK_ISP_AWB_GAIN, awb_buffer)) {
      HAL_LLE1("cannot parse MTK_ISP_AWB_GAIN");
      ret = false;
    } else if (awb_buffer.size() != sizeof(mtk::isphal::UserSettingAwb)) {
      HAL_LLE1("awb_buffer size mismatch. input:%zu, expected:%zu",
          awb_buffer.size(), sizeof(mtk::isphal::UserSettingAwb));
      ret = false;
    } else {
      const_cast<mtk::isphal::IspTuningStatisticsP2*>(&tuning_statistics)->
          reserved[mtk::isphal::kISPExtBif_AwbSetting] =
              mtk::isphal::Buffer((intptr_t)(awb_buffer.array()),
                  0, 0, awb_buffer.size());
      HAL_LLD1("stage:%d set awb gain", stage);
    }
  }

  return true;
}

bool
mtk::ispcf::HalIspPluginAicapture::doAIMUBLDRPostProc(
  const mtk_halisp_metaset& control_from_camsys,
  const mtk_halisp_metaset& control_imgsys,
  const mtk::isphal::IspTuningControl& tuning_control,
  const mtk::isphal::IspTuningStatisticsP2& tuning_statistics,
  const mtk::isphal::IspTuningBufferP2& tuning_data) {
  auto stage = tuning_control.stage;

  if (stage == NSIspTuning::EStage_TR_R2Y) {
    // set DGN gain into AE_GAIN/32
    auto reg_out = reinterpret_cast<mtk_img_uapi_meta_raw_stats_cfg*>(
                                   tuning_data.p2_meta_buffer.getVa());
    HAL_LLD1("%s, before dgn gain:%d", __FUNCTION__,
                   reg_out->dgn_param.gain);
    reg_out->dgn_param.gain = reg_out->dgn_param.gain >> 5;
    HAL_LLD1("%s, after dgn gain:%d", __FUNCTION__,
                   reg_out->dgn_param.gain);
  }

  return true;
}
